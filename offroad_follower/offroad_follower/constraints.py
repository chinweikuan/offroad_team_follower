"""The second layer of the rule program (ADR 0018): constraints that tighten the plan,
applied in the priority order of section 4.1 from the lowest, so that the highest has
the last word.

The robot's motion is predicted along the path at its heading where the robot is, at
the plan's speed, forward when the target is ahead and backward when it is behind.

- Not blocking: the robot, predicted so, must not block (offroad_metrics.social.blocks,
  the test the metrics use) anyone it must make way for: the leader walking on, and a
  member heading toward the leader (rule 4.2). It slows to half its speed, or stops, if
  that is enough. If it blocks them even standing:
  - someone coming from behind: it yields (rule 4.2, defined in 4.3 as moving aside to
    1.5 m). People step around the robot only when it is within 1.2 m of their line
    (offroad_team), so the robot moves its path YIELD_CLEAR to the side of theirs, away
    from them (toward the path's center when they are right behind it), and cuts over
    driving forward at YIELD_SPEED, as a skid-steer robot must. It stays there until
    they are YIELD_DONE past it, or stop, then returns to the path.
  - someone coming from ahead (a member walking back): it stands, and they walk around
    it (rule 4.2 lets it stop for a member not heading toward the leader).
- Not passing between two people closer than PAIR_CLOSE (rule 4.2): the target stays
  STANDOFF short of a pair ahead whose line crosses the path, one on each side of it, or
  one beside it and one on it, whom the robot would have to go around on a side it does
  not choose (the controller does).
- Safety distance: the robot slows as it closes on anyone, the leader included, and
  stops SAFE_GAP from them, body to body; moving away from someone is never limited.
"""

from dataclasses import dataclass, replace
from itertools import combinations

import numpy as np
from offroad_metrics.social import PAIR_CLOSE, blocks, heading_toward
from offroad_safety.safety_filter import HALF_LENGTH, HALF_WIDTH, PERSON_RADIUS, body_gap
from offroad_team.team import LEADER_ID

from offroad_follower.leader_mode import Mode
from offroad_follower.plan import Plan

SAFE_GAP = 1.6  # m, body to body: rule 4.2's 1.5 m and a margin
SLOW_GAIN = 0.5  # 1/s: the speed allowed per meter beyond SAFE_GAP
STANDOFF = SAFE_GAP + HALF_LENGTH + PERSON_RADIUS  # m along the path, center to center
ON_PATH = HALF_WIDTH + PERSON_RADIUS  # m to the side: a person the robot cannot pass by
LOOK = 0.2  # m the robot is moved ahead to see whether it closes on someone
YIELD_CLEAR = SAFE_GAP + HALF_WIDTH + PERSON_RADIUS  # m to the side of their line
YIELD_SPEED = 0.3  # m/s while cutting over to the side
YIELD_AHEAD = 2.0  # m along the path: the target while yielding
YIELD_DONE = 2.0  # m past the robot along the path, center to center
YIELD_MOVING = 0.1  # m/s along the path: someone slower has stopped coming
SAME_LINE = 0.2  # m: someone this close to the robot's line is right behind it


@dataclass
class Memory:
    """What the rule program carries from one step to the next."""

    yield_to: int | None = None  # whom the robot is yielding to
    yield_offset: float = 0.0  # m to the left of the path


def direction(situation, plan: Plan) -> int:
    """+1 forward along the path, -1 backward, 0 standing."""
    ahead = plan.target_s - situation.robot_s
    return 0 if plan.speed <= 0.0 or abs(ahead) < 1e-6 else int(np.sign(ahead))


def velocity(situation, plan: Plan, speed: float) -> np.ndarray:
    h = situation.view.path.heading(situation.robot_s)
    return direction(situation, plan) * speed * np.array([np.cos(h), np.sin(h)])


def not_blocking(situation, plan: Plan) -> Plan:
    view = situation.view
    memory = situation.memory
    if memory.yield_to is not None:
        k = next((i for i, p in enumerate(view.people) if p.id == memory.yield_to), None)
        if (k is None or situation.people_s[k] > situation.robot_s + YIELD_DONE
                or situation.people_along[k] < YIELD_MOVING):
            memory.yield_to = None
        else:
            return _yield(situation, plan, memory.yield_to)
    way = []
    if situation.mode == Mode.FOLLOW:
        way.append(view.leader)
    way += [m for m in view.members
            if heading_toward(m.velocity, view.leader.xy - m.xy)]
    if not way:
        return plan
    pose = np.asarray(view.robot, dtype=float)

    def blocked(speed):
        return [p.id for p in way if blocks(pose, velocity(situation, plan, speed),
                                            p.xy, p.velocity)]

    first = blocked(plan.speed)
    if not first:
        return plan
    for speed in (plan.speed / 2.0, 0.0):
        if not blocked(speed):
            return plan.limit(f'not blocking: {_names(first)}, {speed:.2f} m/s', speed=speed)
    ids = [p.id for p in view.people]
    behind = [i for i in first if situation.people_s[ids.index(i)] < situation.robot_s]
    if behind:
        k = ids.index(max(behind, key=lambda i: situation.people_s[ids.index(i)]))
        d = situation.people_d[k]
        side = situation.robot_d - d
        if abs(side) < SAME_LINE:
            side = -situation.robot_d
        memory.yield_to = ids[k]
        memory.yield_offset = float(d + (1.0 if side >= 0.0 else -1.0) * YIELD_CLEAR)
        return _yield(situation, plan, ids[k])
    # Always noted, even when the robot stands already: it is in the way.
    return replace(plan, speed=0.0, reasons=plan.reasons + (
        f'not blocking: {_names(first)}, blocked even standing',))


def _yield(situation, plan: Plan, who: int) -> Plan:
    offset = situation.memory.yield_offset
    return replace(plan, target_s=situation.robot_s + YIELD_AHEAD, speed=YIELD_SPEED,
                   offset=offset, reasons=plan.reasons + (
                       f'yielding to {_names([who])}: {offset:+.1f} m to the side',))


def not_passing_between(situation, plan: Plan) -> Plan:
    if direction(situation, plan) <= 0:
        return plan
    view = situation.view
    s, d = situation.people_s, situation.people_d - plan.offset
    ids = [p.id for p in view.people]
    xy = np.array([p.xy for p in view.people])
    reach = plan.target_s + STANDOFF
    limit = None
    for i, j in combinations(range(len(ids)), 2):
        if np.hypot(*(xy[i] - xy[j])) >= PAIR_CLOSE:
            continue
        if not (situation.robot_s < s[i] < reach and situation.robot_s < s[j] < reach):
            continue
        side_i = 0 if abs(d[i]) < ON_PATH else np.sign(d[i])
        side_j = 0 if abs(d[j]) < ON_PATH else np.sign(d[j])
        if side_i * side_j < 0 or (side_i == 0) != (side_j == 0):
            stop_at = max(situation.robot_s, min(s[i], s[j]) - STANDOFF)
            if limit is None or stop_at < limit[0]:
                limit = (stop_at, ids[i], ids[j])
    if limit is None:
        return plan
    return plan.limit(f'not passing between {_names(limit[1:])}', target_s=limit[0])


def keep_distance(situation, plan: Plan) -> Plan:
    sign = direction(situation, plan)
    if sign == 0:
        return plan
    view = situation.view
    pose = np.asarray(view.robot, dtype=float)
    moved = pose.copy()
    moved[:2] += velocity(situation, plan, 1.0) * LOOK
    px = np.array([p.x for p in view.people])
    py = np.array([p.y for p in view.people])
    now = body_gap(pose, px, py)[0]
    after = body_gap(moved, px, py)[0]
    closing = after < now
    if not closing.any():
        return plan
    k = int(np.argmin(np.where(closing, now, np.inf)))
    speed = SLOW_GAIN * (now[k] - SAFE_GAP)
    return plan.limit(f'safety: {_names([view.people[k].id])} at {now[k]:.2f} m', speed=speed)


def _names(ids) -> str:
    return ', '.join('leader' if i == LEADER_ID else f'member {i}' for i in ids)
