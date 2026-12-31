"""Recorded episodes as arrays for training (ADR 0023 and 0025), with numpy only.

    data = load(['/data/bc'], FeatureConfig())
    train, validation = split(data)

Each row of an episode after its warm-up becomes an example: the input (features.py) and
the label (route_labels.py): `label`, the teacher's route as 15 points in the robot's
frame of the row and its speed limit, and `stand`, whether it stands still (the points
are then NaN). Behind it is the shadow teacher's (`teacher_route`, `teacher_plan`) when
it ran beside the method, as in DAgger, or else the driving program's (`route`, `plan`)
when the teacher drove, as in behavior cloning. The route gives the points; the decision
of the same tick, stamped the same, gives the speed limit and standing still.

The route is the one nearest in time to the row's observation, of those recorded in the
row and the next: before lockstep a decision often reached the recorder in the next row,
up to 100 ms from its observation (S2 seed 50001, 2026-12-15); in lockstep (ADR 0024) it
is the row's own, at the same time (stage 4). A row whose nearest route is more than
MAX_LABEL_LAG away is left out. An episode is refused when the median lag is over
MAX_MEDIAN_LAG, the error that shifts every label by a step, or when it loses more than
MAX_LATE of its rows: its timing has changed. `label_lag` keeps every row's difference.

A row is left out, and counted by reason, when it is in the warm-up, has no label, a
label too far in time or no leader's path yet, when its frames span more than 10% more
or less than nominal (the simulation fell behind), or when the teacher moves on a route
under 0.25 m, whose direction the recorder does not keep (`short_route`, 0.08 % of rows
in stage 4). Seeds 100000 and up and
scenarios S7 and S8 are the evaluation's (requirements, section 6) and are refused;
seeds 9000 to 9999 are validation's and are never trained on (ADR 0023).
"""

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from offroad_learning.features import VERSION, FeatureConfig, episode_features
from offroad_learning.route_labels import OUTPUTS, ROUTE, SPEED, label_of

WARMUP = 5.0                    # s (offroad_team.team.WARMUP); test_dataset checks it
PERIOD = 0.1                    # s between observations
SPAN_TOLERANCE = 0.1            # of the frames' nominal span
MAX_LABEL_LAG = 0.11            # s between a decision and its row: one tick, and a margin
MAX_MEDIAN_LAG = 0.02           # s, an episode's median |lag|
MAX_LATE = 0.05                 # of an episode's rows left out for their lag
PLAN_SPEED, PLAN_STAND = 3, 4  # offroad_observation's columns of a decision (PLAN_COLUMNS)
VALIDATION_SEEDS = range(9000, 10000)
# Round r of DAgger uses seeds 1000 r to 1000 r + 16; its last is held out of training to
# choose the epoch on the student's own states (`held_out`).
HELD_OUT = 16
TESTING_SEEDS = 100000          # and up
TESTING_SCENARIOS = ('S7', 'S8')
REASONS = ('warm_up', 'no_label', 'label_time', 'no_path', 'span', 'short_route')


@dataclass
class Data:
    """N examples. grid is float16 to halve the memory (cost is a byte scaled to 0-1)."""
    grid: np.ndarray            # (N, 2, 16, 16) float16
    vector: np.ndarray          # (N, D) float32
    label: np.ndarray           # (N, 31) float32: x1, y1 ... x15, y15 m, speed m/s
    episode: np.ndarray         # (N,) int32, index into `episodes`
    row: np.ndarray             # (N,) int32, the row in its recording
    episodes: list = field(default_factory=list)   # dicts: path, scenario, seed, method
    excluded: dict = field(default_factory=dict)   # rows left out, by reason
    config: FeatureConfig = field(default_factory=FeatureConfig)
    stand: np.ndarray | None = None       # (N,) bool: the decision stands still
    label_lag: np.ndarray | None = None   # (N,) float32 s, route minus observation

    def __len__(self) -> int:
        return len(self.label)

    @property
    def scenario(self) -> np.ndarray:
        return np.array([e['scenario'] for e in self.episodes])[self.episode]

    @property
    def seed(self) -> np.ndarray:
        return np.array([e['seed'] for e in self.episodes], dtype=np.int64)[self.episode]

    def subset(self, mask: np.ndarray) -> 'Data':
        """The examples where mask is true; episode indices keep pointing at `episodes`."""
        return Data(self.grid[mask], self.vector[mask], self.label[mask],
                    self.episode[mask], self.row[mask], self.episodes, {}, self.config,
                    None if self.stand is None else self.stand[mask],
                    None if self.label_lag is None else self.label_lag[mask])


def label_source(rec, method: str) -> dict:
    """The teacher's route and decision as recorded per row: the shadow teacher's where
    there is one, else the driving program's when the teacher drove; NaN otherwise.
    'route' (n, k, 2) in odom, 'length' (n,), 'stamp' (n,), 'decision' (n, columns)."""
    out = {'route': np.array(rec['teacher_route'], dtype=float),
           'length': np.array(rec['teacher_route_length'], dtype=float),
           'stamp': np.array(rec['teacher_route_time'], dtype=float),
           'decision': np.array(rec['teacher_plan'], dtype=float)}
    if method.startswith('teacher'):
        missing = ~np.isfinite(out['stamp'])
        for key, column in (('route', 'route'), ('length', 'route_length'),
                            ('stamp', 'route_time'), ('decision', 'plan')):
            out[key][missing] = rec[column][missing]
    return out


def nearest(time: np.ndarray, stamp: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(row per row, its lag in s): of the row and the next, the one whose stamp is nearest
    the row's time; the row itself, and a NaN lag, where neither has one."""
    lag_here = stamp - time
    lag_next = np.full(len(time), np.nan)
    lag_next[:-1] = stamp[1:] - time[:-1]
    take_next = np.isfinite(lag_next) & ~(np.abs(lag_here) <= np.abs(lag_next))
    return np.arange(len(time)) + take_next, np.where(take_next, lag_next, lag_here)


def selected_rows(rec, decision: np.ndarray, lag: np.ndarray,
                  config: FeatureConfig) -> dict:
    """Boolean masks (n,): 'keep', and one per reason a row is left out up to 'span', each
    counting only rows not left out for an earlier reason. decision (n, columns) is the
    one nearest each row."""
    time = rec['time']
    start = float(rec['episode_start'])
    masks = {'warm_up': ~(time >= start + WARMUP) if start >= 0.0
             else np.ones(len(time), dtype=bool)}
    left = masks['warm_up'].copy()
    masks['no_label'] = ~left & ~(np.isfinite(lag)
                                  & np.isfinite(decision[:, [PLAN_SPEED, PLAN_STAND]]).all(axis=1))
    left |= masks['no_label']
    masks['label_time'] = ~left & ~(np.abs(lag) <= MAX_LABEL_LAG)
    left |= masks['label_time']
    masks['no_path'] = ~left & (rec['leader_path_length'] < 2)
    left |= masks['no_path']
    back = config.history() - 1
    nominal = back * PERIOD
    span = np.full(len(time), np.nan)
    span[back:] = time[back:] - time[:len(time) - back]
    masks['span'] = ~left & ~(np.abs(span - nominal) <= SPAN_TOLERANCE * nominal)
    left |= masks['span']
    masks['keep'] = ~left
    return masks


def _meta(npz: Path) -> dict:
    meta_path = npz.with_suffix('.json')
    return json.loads(meta_path.read_text()) if meta_path.exists() else {}


def load(dirs, config: FeatureConfig = FeatureConfig()) -> Data:
    """Every saved episode (<name>.npz with the runner's <name>.json) in `dirs`."""
    parts, episodes = [], []
    excluded = dict.fromkeys(REASONS, 0)
    for npz in sorted(p for d in map(Path, dirs) for p in d.glob('*.npz')
                      if not p.name.endswith('.partial.npz')):
        meta = _meta(npz)
        if meta and not meta.get('saved', True):
            continue
        rec = np.load(npz)
        scenario, seed = str(rec['scenario']), int(rec['seed'])
        if int(rec['vector_version']) != VERSION:
            raise ValueError(f'{npz}: observation version {int(rec["vector_version"])}, '
                             f'not {VERSION}')
        if seed >= TESTING_SEEDS or scenario in TESTING_SCENARIOS:
            raise ValueError(f'{npz}: {scenario} seed {seed} is for the evaluation only')
        method = meta.get('method', '')
        if 'teacher_route' not in rec.files:
            raise ValueError(f'{npz}: no routes recorded (ADR 0025)')
        source = label_source(rec, method)
        at, lag = nearest(rec['time'], source['stamp'])
        decision = source['decision'][at]
        masks = selected_rows(rec, decision, lag, config)
        late = masks['label_time'].sum()
        if late > MAX_LATE * max(1, late + masks['keep'].sum()):
            raise ValueError(f'{npz}: {late} rows with no route within '
                             f'{MAX_LABEL_LAG * 1000:.0f} ms; has the timing changed?')
        median = float(np.median(np.abs(lag[masks['keep']]))) if masks['keep'].any() else 0
        if median > MAX_MEDIAN_LAG:
            raise ValueError(f'{npz}: routes a median {median * 1000:.0f} ms from their '
                             'rows; has the timing changed?')
        keep = np.flatnonzero(masks['keep'])
        stand = decision[keep, PLAN_STAND] > 0.5
        label = np.full((len(keep), len(OUTPUTS)), np.nan, dtype=np.float32)
        label[:, SPEED] = np.where(stand, 0.0, decision[keep, PLAN_SPEED])
        poses = rec['robot_pose']   # read once: each read unzips
        short = np.zeros(len(keep), dtype=bool)
        for i, k in enumerate(keep):
            if stand[i]:
                continue
            points = label_of(source['route'][at[k]], source['length'][at[k]],
                              (poses[k, 0], poses[k, 1], poses[k, 5]))
            if points is None:
                short[i] = True
            else:
                label[i, ROUTE] = points
        masks['short_route'] = np.zeros(len(rec['time']), dtype=bool)
        masks['short_route'][keep[short]] = True
        for reason in REASONS:
            excluded[reason] += int(masks[reason].sum())
        keep, label, stand = keep[~short], label[~short], stand[~short]
        # x, y, yaw from /odom (ADR 0028): read only when the frames are moved by them
        poses = poses[:, [0, 1, 5]] if config.ego_frames else None
        vector, grid = episode_features(rec['vector'], rec['leader_path'],
                                        rec['leader_path_length'], config, keep, poses)
        parts.append((grid.astype(np.float16), vector, label,
                      np.full(len(keep), len(episodes), dtype=np.int32),
                      keep.astype(np.int32), stand, lag[keep].astype(np.float32)))
        episodes.append({'path': str(npz), 'scenario': scenario, 'seed': seed,
                         'method': method})
    if not parts:
        raise ValueError(f'no episodes in {", ".join(map(str, dirs))}')
    grid, vector, label, episode, row, stand, lag = (np.concatenate(p)
                                                     for p in zip(*parts))
    return Data(grid, vector, label, episode, row, episodes, excluded, config, stand, lag)


def split(data: Data, validation_seeds=VALIDATION_SEEDS) -> tuple[Data, Data]:
    """(train, validation), by seed: never by row, as rows of one episode are nearly the
    same (ADR 0022)."""
    validation = np.isin(data.seed, list(validation_seeds))
    return data.subset(~validation), data.subset(validation)


def held_out(data: Data) -> tuple[Data, Data]:
    """(train, held out): the DAgger rounds' last seeds (1000 r + 16), where the student
    drove and the teacher labelled in shadow, set apart and reported on the student's
    own states. Under ADR 0022 they chose the epoch, the validation seeds' loss having
    risen as DAgger data grew; under 0023 the validation seeds choose it, six held-out
    episodes a round having followed one state (ADR 0023, note of 2026-12-19). Empty
    before any DAgger round."""
    seed = data.seed
    selection = (seed >= 1000) & (seed < VALIDATION_SEEDS[0]) & (seed % 1000 == HELD_OUT)
    return data.subset(~selection), data.subset(selection)
