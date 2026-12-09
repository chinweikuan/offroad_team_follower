"""One recorded episode, ready for the metrics (ADR 0013, ADR 0017).

The recorder (offroad_observation) saves a row about every 0.1 s of simulated time with
the robot's true pose and velocity and every person's true position and state. Here the
rows of the warm-up are dropped, and positions are projected onto the trail: s is the
distance along it.

Each row stands for the time until the next one, at most GAP_LIMIT: during a longer gap
between rows nothing is known, so it counts for no metric. Episodes with such gaps are
reported (`gaps`).
"""

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from offroad_team.team import LEADER_ID, WARMUP
from offroad_team.trail import Trail

GAP_LIMIT = 0.5  # s: rows come every 0.1 to 0.2 s; a longer gap is missing data


@dataclass
class Episode:
    """Rows after the warm-up. Arrays have one entry per row; people are columns."""

    time: np.ndarray            # s since the end of the warm-up
    robot_s: np.ndarray         # m along the trail
    robot_speed: np.ndarray     # m/s, true linear velocity
    people_s: np.ndarray        # (rows, people) m along the trail
    people_state: np.ndarray    # (rows, people) offroad_msgs/Person STATE_*
    leader: int                 # the leader's column
    meta: dict = field(default_factory=dict)  # the runner's .json
    # World coordinates, for distances between bodies (safety and social metrics).
    robot_pose: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))  # x, y, yaw
    people_xy: np.ndarray = field(default_factory=lambda: np.zeros((0, 0, 2)))
    filter_cause: np.ndarray = field(  # offroad_msgs/SafetyFilter CAUSE_*, per row
        default_factory=lambda: np.zeros(0, dtype=np.uint8))
    tilt: np.ndarray = field(default_factory=lambda: np.zeros(0))  # rad from upright
    robot_turn: np.ndarray = field(default_factory=lambda: np.zeros(0))  # rad/s, true

    def segments(self) -> list[slice]:
        """Runs of rows without a gap over GAP_LIMIT between them."""
        cuts = np.where(np.diff(self.time) > GAP_LIMIT)[0] + 1
        bounds = np.r_[0, cuts, len(self.time)]
        return [slice(a, b) for a, b in zip(bounds[:-1], bounds[1:])]

    @property
    def weight(self) -> np.ndarray:
        """s each row stands for: the time to the next row, capped at GAP_LIMIT."""
        if len(self.time) == 0:
            return np.zeros(0)
        dt = np.diff(self.time)
        last = np.median(dt) if len(dt) else 0.0
        return np.minimum(np.append(dt, last), GAP_LIMIT)

    @property
    def duration(self) -> float:
        """s of the episode after the warm-up that rows cover."""
        return float(self.weight.sum())

    @property
    def gaps(self) -> int:
        """Gaps between rows longer than GAP_LIMIT."""
        return int((np.diff(self.time) > GAP_LIMIT).sum())

    @property
    def leader_s(self) -> np.ndarray:
        return self.people_s[:, self.leader]

    @property
    def leader_state(self) -> np.ndarray:
        return self.people_state[:, self.leader]


def load(json_path: Path, trail: Trail) -> Episode | None:
    """The episode next to the runner's .json, or None if its recording was not saved."""
    json_path = Path(json_path)
    meta = json.loads(json_path.read_text())
    npz = json_path.with_suffix('.npz')
    if not meta.get('saved', False) or not npz.exists():
        return None
    data = np.load(npz)
    start = float(data['episode_start'])
    time = data['time']
    rows = (time >= start + WARMUP) if start >= 0.0 else np.zeros(len(time), dtype=bool)
    pose, people = data['robot_pose'][rows], data['people_xyz'][rows]
    ok = ~np.isnan(pose[:, 0]) & ~np.isnan(people[:, :, 0]).any(axis=1)
    pose, people = pose[ok], people[ok]

    def along(xy):
        return np.array([trail.project(x, y)[0] for x, y in xy])

    ids = [int(i) for i in data['people_ids']]
    return Episode(
        time=time[rows][ok] - (start + WARMUP),
        robot_s=along(pose[:, :2]),
        robot_speed=data['robot_twist'][rows][ok, 0],
        people_s=np.stack([along(people[:, k, :2]) for k in range(len(ids))], axis=1)
        if len(pose) else np.zeros((0, len(ids))),
        people_state=data['people_state'][rows][ok],
        leader=ids.index(LEADER_ID),
        meta=meta,
        robot_pose=pose[:, [0, 1, 5]],
        people_xy=people[:, :, :2],
        filter_cause=data['filter_cause'][rows][ok],
        robot_turn=data['robot_twist'][rows][ok, 1],
        tilt=np.arccos(np.clip(np.cos(data['roll'][rows][ok]) * np.cos(data['pitch'][rows][ok]),
                               -1.0, 1.0)))
