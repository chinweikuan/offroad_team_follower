"""Check a method's absolute thresholds, in every run of every scenario.

    ros2 run offroad_metrics check_absolute metrics.csv

The table is what compute_metrics writes. The acceptance asks that every absolute
threshold be met in every scenario (requirements, section 5.3), and each is per run, so
every run must meet it: one close call is not made up for by nine runs far away (ADR
0017, note of 2026-12-13). For each scenario and threshold this gives the runs, those
that fail it with their seeds, and the worst value.

The robot-caused minimum distance is empty in a run where the robot never approached
anyone; such a run meets it. The time closer than 1.5 m is also reported over the runs
without people interventions (requirements, note 2): their number and their longest.
"""

import argparse
import math
import operator
from pathlib import Path
from typing import Callable, NamedTuple

from offroad_metrics.compare import number, read_table


class Absolute(NamedTuple):
    column: str
    meets: Callable[[float, float], bool]   # meets(value, limit)
    limit: float
    worst: Callable                         # of the values, the worst: min or max


# The absolute thresholds (requirements, section 5.2).
ABSOLUTE = (
    Absolute('min_robot_caused_gap', operator.ge, 0.5, min),
    Absolute('robot_caused_close_s', operator.le, 5.0, max),
    Absolute('passes_between', operator.eq, 0.0, max),
    Absolute('tipped', operator.eq, 0.0, max),
)
EPS = 1e-9


def _meets(threshold: Absolute, value: float) -> bool:
    if math.isnan(value):
        return True     # nothing to measure: the robot approached no one
    if threshold.meets is operator.eq:
        return abs(value - threshold.limit) < EPS
    if threshold.meets is operator.ge:
        return value >= threshold.limit - EPS
    return value <= threshold.limit + EPS


def check(rows: list[dict]) -> list[dict]:
    """One row per scenario and threshold: `runs`, `failed` (how many), `seeds` that
    failed, `worst` value. Every episode must have been saved."""
    by_scenario = {}
    for row in rows:
        if row.get('status', 'ok') != 'ok':
            raise ValueError(f'{row["scenario"]} seed {row["seed"]} is {row["status"]}; '
                             'run it again')
        by_scenario.setdefault(row['scenario'], []).append(row)
    out = []
    for scenario in sorted(by_scenario):
        runs = by_scenario[scenario]
        for t in ABSOLUTE:
            values = [number(r[t.column]) for r in runs]
            seeds = [int(r['seed']) for r, v in zip(runs, values) if not _meets(t, v)]
            measured = [v for v in values if not math.isnan(v)]
            out.append({'scenario': scenario, 'metric': t.column, 'limit': t.limit,
                        'runs': len(runs), 'failed': len(seeds), 'seeds': seeds,
                        'worst': t.worst(measured) if measured else float('nan')})
    return out


def without_people_interventions(rows: list[dict]) -> list[dict]:
    """Per scenario, the runs without people interventions and their longest time
    closer than 1.5 m (requirements, note 2). Reported, not judged."""
    by_scenario = {}
    for row in rows:
        by_scenario.setdefault(row['scenario'], []).append(row)
    out = []
    for scenario in sorted(by_scenario):
        clean = [number(r['robot_caused_close_s']) for r in by_scenario[scenario]
                 if number(r['people_interventions']) == 0]
        out.append({'scenario': scenario, 'runs': len(clean),
                    'longest_close_s': max(clean) if clean else float('nan')})
    return out


def acceptance(checked: list[dict]) -> str:
    """The absolute part of the acceptance: met in every run, or what failed where."""
    failed = [r for r in checked if r['failed']]
    if not failed:
        return 'absolute thresholds: met in every run of every scenario'
    return 'absolute thresholds not met: ' + '; '.join(
        f'{r["scenario"]} {r["metric"]} in {r["failed"]} of {r["runs"]} runs '
        f'(seeds {", ".join(map(str, r["seeds"]))})' for r in failed)


def _cell(value) -> str:
    if isinstance(value, float):
        return '' if math.isnan(value) else f'{value:.4g}'
    if isinstance(value, list):
        return ' '.join(map(str, value))
    return str(value)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('metrics', type=Path, help='compute_metrics CSV of one method')
    args = parser.parse_args(argv)
    rows = read_table(args.metrics)
    try:
        checked = check(rows)
    except ValueError as error:
        parser.error(str(error))
    columns = ('scenario', 'metric', 'limit', 'runs', 'failed', 'worst', 'seeds')
    print(','.join(columns))
    for r in checked:
        print(','.join(_cell(r[c]) for c in columns))
    print('\nscenario,runs_without_people_interventions,longest_close_s')
    for r in without_people_interventions(rows):
        print(f'{r["scenario"]},{r["runs"]},{_cell(r["longest_close_s"])}')
    print()
    print(acceptance(checked))


if __name__ == '__main__':
    main()
