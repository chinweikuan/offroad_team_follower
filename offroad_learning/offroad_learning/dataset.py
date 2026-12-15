"""Recorded episodes as arrays for training (ADR 0022), with numpy only.

    data = load(['/data/bc'], FeatureConfig())
    train, validation = split(data)

Each row of an episode after its warm-up becomes an example: the input (features.py) and
the label, the teacher's command in that same row, clipped to the robot's limits and
scaled to -1 to 1 (`scale`; `to_command` undoes it). The command in row k is the one
nearest in time to row k's observation: the teacher computes its commands at 20 Hz from
its own inputs, not from the observation, and the latest one when an observation arrives
is a median 0 to 20 ms old, the next 76 to 96 ms later (measured on S1 seed 0,
2026-12-14). Behind the label is the teacher's shadow command (`teacher_cmd`) when it
ran beside the method, as in DAgger, or else the command before the safety filter
(`cmd_raw`) when the teacher drove, as in behavior cloning.

A row is left out, and counted by reason, when it is in the warm-up, has no label or no
leader's path yet, or when its frames span more than 10% more or less than nominal (the
simulation fell behind). Seeds 100000 and up and scenarios S7 and S8 are the evaluation's
(requirements, section 6) and are refused.
"""

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from offroad_learning.features import VERSION, FeatureConfig, episode_features

WARMUP = 5.0                    # s (offroad_team.team.WARMUP); test_dataset checks it
PERIOD = 0.1                    # s between observations
SPAN_TOLERANCE = 0.1            # of the frames' nominal span
LIMITS = np.array([[-0.5, 1.0],  # linear m/s
                   [-1.5, 1.5]])  # angular rad/s (ADR 0022)
VALIDATION_SEEDS = range(9000, 9005)
# Round r of DAgger uses seeds 1000 r to 1000 r + 16; its last is held out of training to
# choose the epoch on the student's own states (`held_out`).
HELD_OUT = 16
TESTING_SEEDS = 100000          # and up
TESTING_SCENARIOS = ('S7', 'S8')
REASONS = ('warm_up', 'no_label', 'no_path', 'span')


def scale(command: np.ndarray) -> np.ndarray:
    """(..., 2) commands, (linear, angular), clipped and scaled to -1 to 1."""
    low, high = LIMITS[:, 0], LIMITS[:, 1]
    return (2.0 * (np.clip(command, low, high) - low) / (high - low) - 1.0)


def to_command(label: np.ndarray) -> np.ndarray:
    """The inverse of scale: (..., 2) labels to (linear m/s, angular rad/s)."""
    low, high = LIMITS[:, 0], LIMITS[:, 1]
    return low + (np.asarray(label, dtype=float) + 1.0) * (high - low) / 2.0


@dataclass
class Data:
    """N examples. grid is float16 to halve the memory (cost is a byte scaled to 0-1)."""
    grid: np.ndarray            # (N, 2, 16, 16) float16
    vector: np.ndarray          # (N, D) float32
    label: np.ndarray           # (N, 2) float32, scaled
    episode: np.ndarray         # (N,) int32, index into `episodes`
    row: np.ndarray             # (N,) int32, the row in its recording
    episodes: list = field(default_factory=list)   # dicts: path, scenario, seed, method
    excluded: dict = field(default_factory=dict)   # rows left out, by reason
    config: FeatureConfig = field(default_factory=FeatureConfig)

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
                    self.episode[mask], self.row[mask], self.episodes, {}, self.config)


def label_source(rec, method: str) -> np.ndarray:
    """(n, 2) the teacher's command per row: its shadow command where there is one, else
    the command before the filter when the teacher drove; NaN otherwise."""
    label = np.array(rec['teacher_cmd'], dtype=float)
    if method.startswith('teacher'):
        missing = ~np.isfinite(label).all(axis=1)
        label[missing] = rec['cmd_raw'][missing]
    return label


def selected_rows(rec, label: np.ndarray, config: FeatureConfig) -> dict:
    """Boolean masks (n,): 'keep', and one per reason a row is left out, each counting
    only rows not left out for an earlier reason."""
    time = rec['time']
    start = float(rec['episode_start'])
    masks = {'warm_up': ~(time >= start + WARMUP) if start >= 0.0
             else np.ones(len(time), dtype=bool)}
    left = masks['warm_up'].copy()
    masks['no_label'] = ~left & ~np.isfinite(label).all(axis=1)
    left |= masks['no_label']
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
        label = label_source(rec, method)
        masks = selected_rows(rec, label, config)
        for reason in REASONS:
            excluded[reason] += int(masks[reason].sum())
        keep = np.flatnonzero(masks['keep'])
        vector, grid = episode_features(rec['vector'], rec['leader_path'],
                                        rec['leader_path_length'], config, keep)
        parts.append((grid.astype(np.float16), vector,
                      scale(label[keep]).astype(np.float32),
                      np.full(len(keep), len(episodes), dtype=np.int32),
                      keep.astype(np.int32)))
        episodes.append({'path': str(npz), 'scenario': scenario, 'seed': seed,
                         'method': method})
    if not parts:
        raise ValueError(f'no episodes in {", ".join(map(str, dirs))}')
    grid, vector, label, episode, row = (np.concatenate(p) for p in zip(*parts))
    return Data(grid, vector, label, episode, row, episodes, excluded, config)


def split(data: Data, validation_seeds=VALIDATION_SEEDS) -> tuple[Data, Data]:
    """(train, validation), by seed: never by row, as rows of one episode are nearly the
    same (ADR 0022)."""
    validation = np.isin(data.seed, list(validation_seeds))
    return data.subset(~validation), data.subset(validation)


def held_out(data: Data) -> tuple[Data, Data]:
    """(train, selection): the DAgger rounds' last seeds (1000 r + 16), where the student
    drove and the teacher labelled in shadow, set apart to choose the epoch. Validation
    seeds 9000 to 9004 are the teacher's own driving; once the data is mostly the
    student's, their loss rises while it learns to recover, and stops training early.
    The selection is empty before any DAgger round."""
    seed = data.seed
    selection = (seed >= 1000) & (seed < VALIDATION_SEEDS[0]) & (seed % 1000 == HELD_OUT)
    return data.subset(~selection), data.subset(selection)
