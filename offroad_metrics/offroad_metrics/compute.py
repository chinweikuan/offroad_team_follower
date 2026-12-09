"""Compute the metrics of every recorded episode in a directory, one row per episode.

    ros2 run offroad_metrics compute_metrics <runs directory> --out metrics.csv

The directory is what run_episodes writes: a .json per episode and, if the recording
was saved, a .npz. Every episode gets a row:

- `status`: `ok`, or `not_saved` when the recording is missing (a timeout of the
  runner, not the method's doing; its metrics are empty and it is run again);
- `end` and `failure` as the episode ended. A failed episode's metrics cover the time
  until it failed, with `duration_s` telling how long that was; how failures enter the
  comparison is decided when the results are combined (phase 4, ADR 0017);
- `gaps`: gaps between rows over GAP_LIMIT, whose time counts for no metric.
"""

import argparse
import csv
import json
import math
import sys
from pathlib import Path

from offroad_team.trail import Trail
from offroad_worlds.dem import DEFAULT, DemTerrain

from offroad_metrics.episode import load
from offroad_metrics.safety import safety_metrics
from offroad_metrics.smoothness import smoothness_metrics
from offroad_metrics.social import social_metrics
from offroad_metrics.task import task_metrics
from offroad_metrics.terrain import terrain_metrics

META = ('scenario', 'seed', 'method', 'commit', 'end', 'failure')


def episode_row(json_path: Path, trail: Trail) -> dict:
    meta = json.loads(Path(json_path).read_text())
    row = {key: meta.get(key) for key in META}
    ep = load(json_path, trail)
    if ep is None:
        row['status'] = 'not_saved'
        return row
    row.update(status='ok', duration_s=round(ep.duration, 2), gaps=ep.gaps)
    row.update(task_metrics(ep))
    row.update(safety_metrics(ep))
    row.update(social_metrics(ep))
    row.update(terrain_metrics(ep))
    row.update(smoothness_metrics(ep))
    return row


def _cell(value):
    if isinstance(value, float):
        return '' if math.isnan(value) else f'{value:.4g}'
    return '' if value is None else value


def write_csv(rows: list[dict], out) -> None:
    columns = []
    for row in rows:
        columns += [key for key in row if key not in columns]
    writer = csv.DictWriter(out, fieldnames=columns)
    writer.writeheader()
    for row in rows:
        writer.writerow({key: _cell(row.get(key)) for key in columns})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('runs', type=Path, help='directory written by run_episodes')
    parser.add_argument('--out', type=Path, help='CSV file; standard output if not given')
    parser.add_argument('--terrain', default=DEFAULT, help='terrain the episodes ran on')
    args = parser.parse_args(argv)

    trail = Trail(DemTerrain(args.terrain).trail)
    paths = sorted(args.runs.glob('*.json'))
    if not paths:
        parser.error(f'no episode .json in {args.runs}')
    rows = [episode_row(path, trail) for path in paths]
    if args.out is None:
        write_csv(rows, sys.stdout)
    else:
        with open(args.out, 'w', newline='') as out:
            write_csv(rows, out)
        missing = sum(row['status'] != 'ok' for row in rows)
        print(f'{len(rows)} episodes, {missing} not saved -> {args.out}')


if __name__ == '__main__':
    main()
