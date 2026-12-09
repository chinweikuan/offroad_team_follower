"""Terrain metrics (requirements, section 5.2; ADR 0013, ADR 0017).

- Tipping over: the body tilts more than TIP_ANGLE from upright. A tipped episode ends
  there (offroad_episode, ending.py), so it counts at most once.
- Stuck: the leader in same-direction travel (walking) and more than LEADER_DISTANCE
  ahead along the trail has held for STUCK_TIME, and the robot has stayed within
  STUCK_MOVE of where it was then all along; so the rules ask it to move and it does
  not. As ending.py's stuck end, with the metric's time and distance. Stretches stuck are
  merged when at most MERGE apart, as interventions are, and each counts once.
"""

import math

import numpy as np

from offroad_metrics.episode import Episode
from offroad_metrics.safety import MERGE
from offroad_metrics.task import leader_distance, same_direction

TIP_ANGLE = math.radians(60.0)
LEADER_DISTANCE = 20.0  # m along the trail
STUCK_TIME = 10.0       # s
STUCK_MOVE = 0.1        # m


def tipped(ep: Episode) -> bool:
    return bool((ep.tilt > TIP_ANGLE).any())


def stuck(ep: Episode) -> np.ndarray:
    """(rows,): the robot is stuck in that row."""
    n = len(ep.time)
    out = np.zeros(n, dtype=bool)
    situation = same_direction(ep) & (leader_distance(ep) > LEADER_DISTANCE)
    since = 0  # the first row of the current stretch of the situation
    for k in range(n):
        if not situation[k]:
            since = k + 1
            continue
        if ep.time[k] - ep.time[since] < STUCK_TIME - 1e-9:
            continue
        # The row STUCK_TIME s ago, or the one just before it, within the situation.
        first = max(int(np.searchsorted(ep.time, ep.time[k] - STUCK_TIME + 1e-9)) - 1, since)
        moved = np.hypot(*(ep.robot_pose[first:k + 1, :2] - ep.robot_pose[first, :2]).T)
        out[k] = bool(moved.max() < STUCK_MOVE)
    return out


def stuck_events(ep: Episode, rows: np.ndarray | None = None) -> list[float]:
    """Start of each stretch stuck, merged when at most MERGE apart."""
    rows = stuck(ep) if rows is None else rows
    starts, last = [], -math.inf
    for k in np.where(rows)[0]:
        if ep.time[k] - last > MERGE + 1e-9:
            starts.append(float(ep.time[k]))
        last = ep.time[k]
    return starts


def terrain_metrics(ep: Episode) -> dict:
    rows = stuck(ep)
    tilt = math.degrees(float(ep.tilt.max())) if len(ep.tilt) else float('nan')
    return {
        'tipped': tipped(ep),
        'max_tilt_deg': round(tilt, 1),
        'stuck_events': len(stuck_events(ep, rows)),
        'stuck_s': round(float(ep.weight[rows].sum()), 2),
    }
