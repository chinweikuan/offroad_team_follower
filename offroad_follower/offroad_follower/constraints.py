"""The second layer of the rule program (ADR 0018): constraints that tighten the plan,
applied in the priority order of section 4.1 from the lowest, so that the highest has
the last word.

The robot's motion is predicted along the route (route.py) where the robot is, at the
plan's speed, forward when the target is ahead and backward when it is behind: along the
path, turned toward the plan's offset as the route blends to it over BLEND.

- Not blocking: the robot, predicted so, must not block (offroad_metrics.social.blocks,
  the test the metrics use) anyone it must make way for: the leader walking on, and a
  member heading toward the leader (rule 4.2). It slows to half its speed, or stops, if
  that is enough. If it blocks them even standing:
  - someone coming from behind: it yields (rule 4.2, defined in 4.3 as moving aside to
    1.5 m). People step around the robot only when it is within 1.2 m of their line
    (offroad_team), so the robot moves its path YIELD_CLEAR to the side of theirs, away
    from them (toward the path's center when they are right behind it), and cuts over
    driving forward at YIELD_SPEED: commanded by speed and turn rate, it cannot move
    sideways. It stays there until they are YIELD_DONE past it, or stop, then returns to
    the path. Someone already within YIELD_TOO_CLOSE, body to body, is stepping around
    the robot: it does not cut over, which would turn into them (0.59 m once, in S6),
    and keeps its plan: standing, they walk around it; driving on, it does not stop in
    front of them. Stopping there made a member walking 2 m behind it close in, and the
    robot stop and go, blocked 39 s.
  - someone already passing beside it, within YIELD_TOO_CLOSE and more than BESIDE to
    its side, walking on, and alongside, their front past its rear, or still behind it
    but OVERTAKING_GAIN faster than its plan: it stands until they are by. Keeping its
    plan, the robot kept ahead of an overtaking member at their speed, side by side
    0.44 m apart (S7); driving on at YIELD_SPEED, on a bend of the leader's line, it
    turned toward one and came within 0.32 m of them (phase 2.d). Someone behind at about its pace is not
    passing: following the leader's line, up to 0.5 m off the trail's center, the robot
    had members drifting 1 m to its side, who then counted as passing and not as behind
    it; it slowed, and they passed (phase 2.d). Without the gain, the robot kept ahead
    of overtakers until they came alongside, blocking them 1.3 s longer per episode.
  - someone coming from ahead (a member walking back): it stands, and they walk around
    it (rule 4.2 lets it stop for a member not heading toward the leader).
- Passing a resting member (rule 4.2): a member resting on the path within PASS_AHEAD
  ahead, with nobody else within PAIR_CLOSE of them, is passed PASS_CLEAR to the side
  of their line, away from it (on the robot's side when they are right on the path), at
  PASS_SPEED at most, until the robot is PASS_DONE past them. Once past, they count as
  behind it (team position). The leader is never passed, and someone resting beside
  others is waited for: passing would mean passing between them. PASS_CLEAR is 0.4 m
  wider than yielding's: at YIELD_CLEAR the safety distance would stop the robot
  alongside them, 1.6 m body to body. Also while closing in on a stopped leader, who may
  be waiting for the one resting. It does not start while someone walking comes up within
  PASS_BEHIND behind it: they pass the robot and the resting member first, and a robot
  cutting over then would cut into them. Meanwhile it waits PASS_ROOM behind the resting
  member, and from closer it first backs up to there: cutting over from the safety
  distance, its first move would bring it closer still, and the safety distance would
  hold it there. From 3.5 m it still did, turning as it went: 5 m leaves the room.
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
from offroad_team.team import LEADER_ID, State

from offroad_follower.leader_mode import Mode
from offroad_follower.plan import Plan
from offroad_follower.route import BLEND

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
YIELD_TOO_CLOSE = 2.0  # m, body to body: someone this close behind is let walk around
ALONGSIDE = HALF_LENGTH + PERSON_RADIUS  # m along the path, center to center, behind it
OVERTAKING_GAIN = 0.3  # m/s faster along the path than the robot's plan
BESIDE = 0.8  # m between the robot's line and theirs: someone farther aside is passing it,
#               between people's drift of 0.5 m and their 1.1 m beside it to pass
#               (offroad_team): at 0.5 m a member drifting behind the robot counted as
#               passing, the robot slowed, and they walked around it
PASS_AHEAD = 8.0  # m along the path: a resting member this close ahead is passed
PASS_CLEAR = YIELD_CLEAR + 0.4  # m to the side of their line: 2.0 m body to body
PASS_SPEED = 0.5  # m/s while passing
PASS_DONE = 2.0  # m along the path, center to center, past them
PASS_BEHIND = 5.0  # m along the path: someone coming up this close behind goes first
PASS_ROOM = 5.0  # m along the path, center to center: room to cut over to PASS_CLEAR


@dataclass
class Memory:
    """What the rule program carries from one step to the next."""

    yield_to: int | None = None  # whom the robot is yielding to
    yield_offset: float = 0.0  # m to the left of the path
    pass_by: int | None = None  # the resting member the robot is passing
    pass_offset: float = 0.0  # m to the left of the path


def direction(situation, plan: Plan) -> int:
    """+1 forward along the path, -1 backward, 0 standing."""
    ahead = plan.target_s - situation.robot_s
    return 0 if plan.speed <= 0.0 or abs(ahead) < 1e-6 else int(np.sign(ahead))


def velocity(situation, plan: Plan, speed: float) -> np.ndarray:
    sign = direction(situation, plan)
    h = float(situation.view.path.heading(situation.robot_s))
    if sign > 0:
        h += np.arctan2(plan.offset - situation.robot_d, BLEND)
    return sign * speed * np.array([np.cos(h), np.sin(h)])


def passing_beside(situation, speed: float) -> list[int]:
    """Indices in view.people of members passing beside the robot, walking on; speed:
    the robot's plan."""
    view = situation.view
    pose = np.asarray(view.robot, dtype=float)
    px = np.array([p.x for p in view.people])
    py = np.array([p.y for p in view.people])
    gaps = body_gap(pose, px, py)[0]
    return [k for k, p in enumerate(view.people)
            if p.id != LEADER_ID and gaps[k] < YIELD_TOO_CLOSE
            and abs(situation.people_d[k] - situation.robot_d) > BESIDE
            and (situation.people_s[k] > situation.robot_s - ALONGSIDE
                 or situation.people_along[k] > speed + OVERTAKING_GAIN)
            and situation.people_along[k] > YIELD_MOVING]


def not_blocking(situation, plan: Plan) -> Plan:
    view = situation.view
    memory = situation.memory
    beside = passing_beside(situation, plan.speed)

    def stand_for_beside(plan):
        if not beside:
            return plan
        return plan.limit(f'not blocking: {_names([view.people[k].id for k in beside])} '
                          'passing beside, standing', speed=0.0)

    if memory.yield_to is not None:
        k = next((i for i, p in enumerate(view.people) if p.id == memory.yield_to), None)
        if (k is None or situation.people_s[k] > situation.robot_s + YIELD_DONE
                or situation.people_along[k] < YIELD_MOVING):
            memory.yield_to = None
        else:
            # Cutting over while someone passes beside turned into them (0.31 m, S7,
            # phase 2.d): it stands until they are by, then cuts over on.
            return stand_for_beside(_yield(situation, plan, memory.yield_to))
    plan = stand_for_beside(plan)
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
        person = view.people[k]
        gap = float(body_gap(pose, np.array([person.x]), np.array([person.y]))[0][0])
        if gap < YIELD_TOO_CLOSE:
            return replace(plan, reasons=plan.reasons + (
                f'not blocking: {_names([ids[k]])} {gap:.1f} m behind, not cutting over',))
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


def pass_resting(situation, plan: Plan) -> Plan:
    view = situation.view
    memory = situation.memory
    if memory.yield_to is not None:
        return plan
    ids = [p.id for p in view.people]
    if memory.pass_by is not None:
        k = ids.index(memory.pass_by) if memory.pass_by in ids else None
        if (k is None or view.people[k].state != State.RESTING
                or situation.robot_s > situation.people_s[k] + PASS_DONE):
            memory.pass_by = None
    if memory.pass_by is None:
        if direction(situation, plan) <= 0:
            return plan
        xy = np.array([p.xy for p in view.people])
        candidates = [
            k for k, p in enumerate(view.people)
            if p.id != LEADER_ID and p.state == State.RESTING
            and 0.0 < situation.people_s[k] - situation.robot_s < PASS_AHEAD
            and abs(situation.people_d[k]) < PASS_CLEAR
            and not any(np.hypot(*(xy[k] - xy[j])) < PAIR_CLOSE
                        for j in range(len(ids)) if j != k)]
        behind = situation.robot_s - situation.people_s
        coming = (behind > 0.0) & (behind < PASS_BEHIND) & (
            situation.people_along > YIELD_MOVING)
        if not candidates:
            return plan
        k = min(candidates, key=lambda i: situation.people_s[i])
        room = situation.people_s[k] - PASS_ROOM
        if coming.any():
            who = view.people[int(np.argmax(np.where(coming, situation.people_s, -np.inf)))].id
            return plan.limit(f'waiting to pass {_names([ids[k]])}: {_names([who])} coming',
                              target_s=max(room, situation.robot_s))
        if situation.robot_s > room + 0.2:
            return replace(plan, target_s=room, speed=min(plan.speed, PASS_SPEED),
                           reasons=plan.reasons + (
                               f'backing up to pass {_names([ids[k]])} resting',))
        d = situation.people_d[k]
        side = -np.sign(d) if abs(d) >= SAME_LINE else np.sign(situation.robot_d - d) or 1.0
        memory.pass_by = ids[k]
        memory.pass_offset = float(d + side * PASS_CLEAR)
    offset = memory.pass_offset
    return replace(plan, speed=min(plan.speed, PASS_SPEED), offset=offset,
                   reasons=plan.reasons + (
                       f'passing {_names([memory.pass_by])} resting: {offset:+.1f} m to the side',))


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
