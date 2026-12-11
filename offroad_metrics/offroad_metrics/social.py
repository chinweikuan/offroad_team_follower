"""Social metrics (requirements, section 5.2; ADR 0017). Everyone is a team member here,
the leader included.

Passing between two people closer than PAIR_CLOSE: the robot's whole footprint goes from
one side of the line through them to the other, crossing it between them, while they
stay that close, and by its own move: with the two held where they were when the robot
was last wholly on one side, it ends wholly on the other. Walking in single file between
two people keeps the footprint across their line, so it never counts; nor does a person
walking past a standing robot, which sweeps the line over it.

Blocking: only where rule 4.2 asks the robot to make way: for a member heading toward
the leader (moving within HEADING of the direction to the leader, rule 4.3) and for the
leader walking on. A leader walking back, whom the robot is to wait for, and a member not
heading toward the leader, for whom it may stop and let them walk around, are not
blocked. Such a person moving faster than MOVING, and the robot ahead of them along their
direction of motion, both predicted at constant velocity for HORIZON s, come within NEAR
of each other, body to body, and closer than now by more than SHRINK. Walking in single
file at the same speed does not shrink the distance and does not count, however close;
standing or going slower in someone's way does.
Velocities are differences of positions VELOCITY_WINDOW s apart: 1 s, not 0.5 s, since a
member drifting sideways while walking steadily 2 m behind the robot showed half-second
speeds up to 0.2 m/s above their mean, and counted as blocked for 30 s an episode (ADR
0017, note of 2026-12-11). Stretches of blocking
someone are merged when at most MERGE apart, as interventions are (safety.py): a member
walking behind the robot speeds up and falls back as it keeps its own gap, and the
blocking flickers. A merged stretch that lasts longer than LONG counts once.
"""

import numpy as np
from offroad_safety.safety_filter import HALF_LENGTH, HALF_WIDTH, body_gap
from offroad_team.team import State

from offroad_metrics.episode import Episode
from offroad_metrics.safety import MERGE

PAIR_CLOSE = 3.0       # m between two people (rule 4.3, "close together")
HORIZON = 3.0          # s of prediction (rule 4.3, "blocking")
NEAR = 1.0             # m, body to body
MOVING = 0.1           # m/s
LONG = 3.0             # s
VELOCITY_WINDOW = 1.0  # s
SHRINK = 0.05          # m over the prediction
HEADING = np.radians(45.0)
TAUS = np.linspace(0.0, HORIZON, 16)
CORNERS = np.array([[HALF_LENGTH, HALF_WIDTH], [HALF_LENGTH, -HALF_WIDTH],
                    [-HALF_LENGTH, -HALF_WIDTH], [-HALF_LENGTH, HALF_WIDTH]])


def _corners(pose: np.ndarray) -> np.ndarray:
    c, s = np.cos(pose[2]), np.sin(pose[2])
    return pose[:2] + CORNERS @ np.array([[c, s], [-s, c]])


def _side(pose, a, b) -> int:
    """+1 or -1: the whole footprint is left or right of the line a -> b; 0: across it."""
    ab = b - a
    rel = _corners(pose) - a
    cross = ab[0] * rel[:, 1] - ab[1] * rel[:, 0]
    return 1 if (cross > 0).all() else -1 if (cross < 0).all() else 0


def _between(point, a, b) -> bool:
    """The point projects onto the segment a-b, between its ends."""
    ab = b - a
    u = np.dot(point - a, ab) / max(np.dot(ab, ab), 1e-9)
    return 0.0 < u < 1.0


def passes_between(ep: Episode) -> list[tuple[float, int, int]]:
    """(time, column, column) of each pass between two people."""
    out = []
    n, m = ep.people_xy.shape[:2]
    for i in range(m):
        for j in range(i + 1, m):
            last, since = 0, 0  # the last whole side, and the row it was seen in
            for k in range(n):
                a, b = ep.people_xy[k, i], ep.people_xy[k, j]
                if np.hypot(*(b - a)) >= PAIR_CLOSE:
                    last = 0
                    continue
                side = _side(ep.robot_pose[k], a, b)
                if side == 0:
                    continue
                if last and side != last:
                    # The two held where they were: the robot's own move took it across,
                    # and it crossed between them (where its path meets their line).
                    held_a, held_b = ep.people_xy[since, i], ep.people_xy[since, j]
                    mid = (ep.robot_pose[since, :2] + ep.robot_pose[k, :2]) / 2.0
                    if (_side(ep.robot_pose[k], held_a, held_b) == side
                            and _between(mid, held_a, held_b)):
                        out.append((float(ep.time[k]), i, j))
                last, since = side, k
    return out


def velocities(ep: Episode, xy: np.ndarray) -> np.ndarray:
    """Velocity of positions (rows, ..., 2) over the last VELOCITY_WINDOW s; zero at
    the start."""
    back = np.searchsorted(ep.time, ep.time - VELOCITY_WINDOW + 1e-9)
    dt = (ep.time - ep.time[back])
    v = np.zeros_like(xy)
    ok = dt > 0
    v[ok] = (xy[ok] - xy[back[ok]]) / dt[ok].reshape((-1,) + (1,) * (xy.ndim - 1))
    return v


def heading_toward(velocity: np.ndarray, to_leader: np.ndarray) -> np.ndarray:
    """Moving within HEADING of the direction to the leader (rule 4.3), over the last
    axis of (..., 2) arrays."""
    cos = np.sum(velocity * to_leader, axis=-1) / np.maximum(
        np.linalg.norm(velocity, axis=-1) * np.linalg.norm(to_leader, axis=-1), 1e-9)
    return cos > np.cos(HEADING)


def must_make_way(ep: Episode, velocity: np.ndarray) -> np.ndarray:
    """(rows, people): rule 4.2 asks the robot to make way for that person: the leader
    walking on, or a member heading toward the leader."""
    n, m = ep.people_xy.shape[:2]
    out = np.zeros((n, m), dtype=bool)
    out[:, ep.leader] = ep.leader_state == State.WALKING
    to_leader = ep.people_xy[:, ep.leader:ep.leader + 1] - ep.people_xy
    members = np.arange(m) != ep.leader
    out[:, members] = heading_toward(velocity, to_leader)[:, members]
    return out


def blocks(robot_pose, robot_velocity, person_xy, person_velocity) -> bool:
    """The robot blocks a person, both predicted at constant velocity for HORIZON s: the
    person moves faster than MOVING, the robot is ahead of them along their motion, and
    they come within NEAR of each other, closer than now by more than SHRINK. Shared with
    the rule program (offroad_follower), so that what it avoids is what is measured."""
    v = np.asarray(person_velocity, dtype=float)
    xy = np.asarray(person_xy, dtype=float)
    pose = np.asarray(robot_pose, dtype=float)
    if np.hypot(*v) <= MOVING or np.dot(pose[:2] - xy, v) <= 0:
        return False
    poses = np.repeat(pose[None, :], len(TAUS), axis=0)
    poses[:, :2] += np.asarray(robot_velocity, dtype=float) * TAUS[:, None]
    people = xy + v * TAUS[:, None]
    predicted = np.diagonal(body_gap(poses, people[:, 0], people[:, 1]))
    return bool(predicted.min() < NEAR and predicted.min() < predicted[0] - SHRINK)


def blocking(ep: Episode) -> np.ndarray:
    """(rows, people): the robot blocks that person in that row."""
    n, m = ep.people_xy.shape[:2]
    out = np.zeros((n, m), dtype=bool)
    if n == 0:
        return out
    pv = velocities(ep, ep.people_xy)
    rv = velocities(ep, ep.robot_pose[:, :2])
    way = must_make_way(ep, pv)
    for k in range(n):
        for j in range(m):
            if way[k, j]:
                out[k, j] = blocks(ep.robot_pose[k], rv[k], ep.people_xy[k, j], pv[k, j])
    return out


def blocking_events(ep: Episode, blocked: np.ndarray | None = None) -> list[tuple[float, int]]:
    """(start, column) of each stretch of blocking someone, merged when at most MERGE
    apart, that lasts longer than LONG."""
    blocked = blocking(ep) if blocked is None else blocked
    events = []
    for j in range(blocked.shape[1]):
        stretches = []
        for k in np.where(blocked[:, j])[0]:
            if stretches and ep.time[k] - stretches[-1][1] <= MERGE + 1e-9:
                stretches[-1][1] = ep.time[k]
            else:
                stretches.append([ep.time[k], ep.time[k]])
        events += [(float(a), j) for a, b in stretches if b - a > LONG]
    return events


def social_metrics(ep: Episode) -> dict:
    blocked = blocking(ep)
    return {
        'passes_between': len(passes_between(ep)),
        'blocking_events': len(blocking_events(ep, blocked)),
        'blocking_s': round(float(ep.weight[blocked.any(axis=1)].sum()), 2),
    }
