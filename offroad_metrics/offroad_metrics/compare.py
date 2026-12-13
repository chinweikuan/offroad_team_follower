"""Compare a method with the baseline, with confidence intervals, from two metric tables.

    ros2 run offroad_metrics compare_methods baseline.csv method.csv --out compare.csv

Both tables are what compute_metrics writes. In a scenario and seed the team follows the
same script whatever the robot does (ADR 0012), so the episodes are paired by scenario
and seed, and each metric is compared by the method minus the baseline over the pairs.
Its 95 % interval is a percentile bootstrap that resamples the pairs within each
scenario, keeping every scenario's number of pairs (ADR 0013, note of 2026-12-13).

The difference is over all scenarios together and over each on its own. A metric that
is empty in a pair, such as a fraction with nothing to measure, leaves that pair out of
it. A rate is the total of its count over the total of its base, so episodes without
anything to evaluate weigh nothing: `correct_stop_rate` is correct stops over evaluated
stops.
"""

import argparse
import csv
import sys
import warnings
from pathlib import Path

import numpy as np

# Columns that are not metrics.
NOT_METRICS = ('scenario', 'seed', 'method', 'commit', 'end', 'failure', 'status')
# A rate: the total of its count over the total of its base.
RATES = {'correct_stop_rate': ('stops_correct', 'stops_evaluated')}
RESAMPLES = 10000
LEVEL = 0.95
RNG_SEED = 0


def read_table(path) -> list[dict]:
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def _number(cell: str) -> float:
    if cell in ('', None):
        return float('nan')
    if cell in ('True', 'False'):
        return float(cell == 'True')
    return float(cell)


def pair(baseline: list[dict], method: list[dict]):
    """Pair the rows by scenario and seed. Returns the keys, sorted, and for each table a
    dict of column -> array in that order. Every episode must be saved and in both."""
    tables = []
    for name, rows in (('baseline', baseline), ('method', method)):
        by_key = {}
        for row in rows:
            key = (row['scenario'], int(row['seed']))
            if key in by_key:
                raise ValueError(f'{name}: {key[0]} seed {key[1]} appears twice')
            if row.get('status', 'ok') != 'ok':
                raise ValueError(f'{name}: {key[0]} seed {key[1]} is {row["status"]}; '
                                 'run it again')
            by_key[key] = row
        tables.append(by_key)
    only = [(name, sorted(set(a) - set(b))) for name, a, b in
            (('baseline', tables[0], tables[1]), ('method', tables[1], tables[0]))]
    missing = '; '.join(f'only in {name}: ' + ', '.join(f'{s} {n}' for s, n in keys)
                        for name, keys in only if keys)
    if missing:
        raise ValueError(f'the episodes do not pair, {missing}')
    keys = sorted(tables[0])
    columns = [c for c in baseline[0] if c not in NOT_METRICS and c in method[0]]
    arrays = [{c: np.array([_number(t[k][c]) for k in keys]) for c in columns}
              for t in tables]
    return keys, arrays[0], arrays[1]


def strata_resamples(scenarios: np.ndarray, resamples: int, rng) -> np.ndarray:
    """Indices of `resamples` bootstrap samples, (resamples, pairs): each scenario's
    pairs drawn with replacement from its own, as many as it has."""
    columns = []
    for s in sorted(set(scenarios)):
        rows = np.flatnonzero(scenarios == s)
        columns.append(rows[rng.integers(0, len(rows), (resamples, len(rows)))])
    return np.concatenate(columns, axis=1)


def _value(col: str, table: dict, idx) -> np.ndarray:
    """The metric over the rows idx (along its last axis): a rate of totals or a mean.
    Returns one value, or one per resample. Empty stays NaN."""
    with warnings.catch_warnings(), np.errstate(invalid='ignore', divide='ignore'):
        warnings.simplefilter('ignore', RuntimeWarning)
        if col in RATES:
            count, base = RATES[col]
            return table[count][idx].sum(axis=-1) / table[base][idx].sum(axis=-1)
        return np.nanmean(table[col][idx], axis=-1)


def _difference(col, baseline, method, idx):
    if col in RATES:
        return _value(col, method, idx) - _value(col, baseline, idx)
    # Per pair, leaving out pairs where either is empty.
    d = {col: method[col] - baseline[col]}
    return _value(col, d, idx)


def compare(baseline: dict, method: dict, scenarios: np.ndarray, resamples=RESAMPLES,
            level=LEVEL, seed=RNG_SEED) -> list[dict]:
    """One row per metric: the pairs it has a value in, the baseline's and the method's
    value, their difference (method minus baseline) and its bootstrap interval."""
    rng = np.random.default_rng(seed)
    idx = strata_resamples(np.asarray(scenarios), resamples, rng)
    every = np.arange(len(scenarios))
    tail = (1.0 - level) / 2.0 * 100.0
    rows = []
    for col in baseline:
        boot = _difference(col, baseline, method, idx)
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            low, high = np.nanpercentile(boot, [tail, 100.0 - tail])
        if col in RATES:
            pairs = len(every)
        else:
            pairs = int(np.sum(~np.isnan(method[col] - baseline[col])))
        rows.append({'metric': col, 'pairs': pairs,
                     'baseline': float(_value(col, baseline, every)),
                     'method': float(_value(col, method, every)),
                     'difference': float(_difference(col, baseline, method, every)),
                     'low': float(low), 'high': float(high)})
    return rows


def compare_tables(baseline_rows, method_rows, **kwargs) -> list[dict]:
    """All scenarios together (scenario `all`), then each on its own."""
    keys, baseline, method = pair(baseline_rows, method_rows)
    scenarios = np.array([s for s, _ in keys])
    out = [dict(scenario='all', **row) for row in compare(baseline, method, scenarios,
                                                           **kwargs)]
    for s in sorted(set(scenarios)):
        rows = scenarios == s
        out += [dict(scenario=s, **row) for row in compare(
            {c: v[rows] for c, v in baseline.items()},
            {c: v[rows] for c, v in method.items()}, scenarios[rows], **kwargs)]
    return out


def _cell(value):
    if isinstance(value, float):
        return '' if np.isnan(value) else f'{value:.4g}'
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('baseline', type=Path, help='compute_metrics CSV of the baseline')
    parser.add_argument('method', type=Path, help='compute_metrics CSV of the method')
    parser.add_argument('--out', type=Path, help='CSV of every scenario; only all of them '
                        'are printed if not given')
    parser.add_argument('--resamples', type=int, default=RESAMPLES)
    args = parser.parse_args(argv)
    try:
        rows = compare_tables(read_table(args.baseline), read_table(args.method),
                              resamples=args.resamples)
    except ValueError as error:
        parser.error(str(error))
    columns = list(rows[0])
    if args.out is None:
        writer = csv.DictWriter(sys.stdout, fieldnames=columns)
        writer.writeheader()
        writer.writerows({c: _cell(r[c]) for c in columns}
                         for r in rows if r['scenario'] == 'all')
    else:
        with open(args.out, 'w', newline='') as out:
            writer = csv.DictWriter(out, fieldnames=columns)
            writer.writeheader()
            writer.writerows({c: _cell(r[c]) for c in columns} for r in rows)
        scenarios = len({r['scenario'] for r in rows}) - 1
        print(f'{scenarios} scenarios -> {args.out}')


if __name__ == '__main__':
    main()
