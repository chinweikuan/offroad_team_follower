"""The team: a leader and members walking along the trail (ADR 0012), without ROS.

Each person has s, the distance along the trail, and d, the offset to its left. Every
step of DT seconds:

- the leader walks at a base speed with small, smooth changes, and stops, backtracks or
  waits when the scenario or the team rule says so;
- each member keeps its own gap to the nearest person ahead who is not resting, up to
  MEMBER_MAX_SPEED, and stops when nobody is ahead; and stays ROBOT_KEEP behind the
  robot when it is nearer ahead, unless the robot has been slower than that person by
  more than ROBOT_SLOWER for ROBOT_PATIENCE: they then pass it, as below;
- the leader, an overtaking member, or a member coming up on someone resting, steps
  aside to pass a slower person within PASS_AHEAD m ahead, until PASS_BEYOND m past them;
  members otherwise stay behind the person they follow;
- everyone steps around the robot the same way, ROBOT_PASS_OFFSET m to its side, when they would reach it within
  ROBOT_PASS_TIME s, or come within ROBOT_PASS_GAP m of it at all, and it is within
  ROBOT_ON_TRAIL m of the trail's center; only the offset changes, not anyone's speed;
- the offset drifts slowly within LATERAL_DRIFT m of the trail's center, but nobody
  steps sideways into someone, or the robot, alongside;
- a weak repulsion pushes apart any two people closer than MIN_SEPARATION m.

Nobody moves during the first WARMUP seconds (ADR 0013). The robot is not part of the
team: people only step around it, and the scenario uses its position to pick people for
events. Times in the scenario count from the end of the warm-up.
"""

from dataclasses import dataclass, field
from enum import IntEnum

import numpy as np

from offroad_team.trail import Trail

DT = 0.1  # s
WARMUP = 5.0  # s

LEADER_ID = 0
MEMBER_IDS = (1, 2, 3)

LEADER_SPEED = (0.4, 0.8)  # m/s, the base speed drawn per episode
LEADER_SPEED_CHANGE = 0.10  # the speed wanders within this fraction of the base
LEADER_SPEED_PERIOD = 20.0  # s between new speed targets
GAP = (3.0, 8.0)  # m, each member's gap to the person ahead, drawn per episode
MEMBER_MAX_SPEED = 1.0  # m/s
FOLLOW_GAIN = 0.5  # 1/s: speed added per meter of gap error
ACCELERATION = 0.5  # m/s^2, the most anyone changes speed per second
LATERAL_DRIFT = 0.5  # m, the offset's range in normal walking
LATERAL_PERIOD = 10.0  # s between new offset targets
LATERAL_SPEED = 0.4  # m/s, how fast anyone drifts sideways
PASS_LATERAL_SPEED = 0.8  # m/s, how fast anyone steps aside to pass: a quick diagonal
#                           step, so that a pass that starts close still clears
PASS_AHEAD = 4.0  # m along the trail: a slower person this close ahead is passed
PASS_BEYOND = 1.0  # m: the pass lasts until this far past them
PASS_OFFSET = 1.0  # m to the side of the person passed
ROBOT_PASS_OFFSET = 1.1  # m to the side of the robot passed, between centers: 0.59 m body
#                          to body beside it (half width 0.26, radius 0.25), above the
#                          0.5 m the robot keeps; at 1.0, 0.49 m, and a robot driving on
#                          beside someone overtaking came within 0.47 m (ADR 0017)
MAX_OFFSET = 1.5  # m, never farther from the trail's center
MIN_SEPARATION = 0.8  # m between centers: two radii of 0.25 m and a margin
REPULSION = 0.5  # fraction of the overlap removed per step
TEAM_SPAN = 30.0  # m, the leader waits when the last member is farther behind
TEAM_RESUME = 25.0  # m, and walks on once the last member is this close
ROBOT_ON_TRAIL = 2.5  # m from the trail's center: a robot farther away is not in the way
ROBOT_CONTACT = 0.6  # m along the trail between centers where a person meets the robot:
#                      its half-length of 0.35 m and a person's radius of 0.25 m
ROBOT_PASS_TIME = 4.0  # s: the robot is passed when it would be reached this soon, so
#                        that a member a little faster than the robot does not step aside
ROBOT_PASS_GAP = 0.5  # m along the trail, body to body: anyone still gaining on the robot
#                       this close passes it, however slowly they gain; at ROBOT_PASS_TIME
#                       alone, someone 0.04 m/s faster started only 0.16 m behind it and
#                       came within 0.02 m of it
ROBOT_KEEP = ROBOT_CONTACT + 1.5  # m along the trail between centers, 1.5 m body to body
#                                  (rule 4.2's safety distance): members ignored the robot
#                                  in keeping their gap, and walked 0.5 to 1 m behind it
#                                  for minutes (ADR 0012, note of 2026-12-12)
ROBOT_SLOWER = 0.2  # m/s: a robot this much slower than the person a member follows is
#                     passed, once it has been for ROBOT_PATIENCE
ROBOT_PATIENCE = 5.0  # s: at once, members passed a robot starting off, or slowing for
#                       the safety distance a moment, and left nobody behind it
OVERTAKE_BEHIND_LEADER = 1.5  # m: an overtake ends at the latest this far behind the leader
ROUTE_END_MARGIN = 5.0  # m before the trail's end, where the leader stops


class State(IntEnum):
    """What a person is doing. The values match offroad_msgs/Person."""

    WALKING = 1
    STOPPED = 2  # the leader, by the scenario, at the route's end or in the warm-up
    BACKTRACKING = 3
    RESTING = 4
    OVERTAKING = 5
    WAITING = 6  # the leader, for the last member (the team rule)


@dataclass
class Person:
    id: int
    s: float  # m along the trail
    d: float  # m to the left of the trail
    gap: float = 0.0  # m, a member's gap to the person ahead
    v: float = 0.0  # m/s along the trail, negative when walking back
    state: State = State.STOPPED
    lateral_target: float = 0.0
    # Set by the scenario. An overtake also sets lateral_target, on overtake_side.
    overtake_side: int = 0  # +1 left, -1 right, 0 not overtaking
    overtake_until: float = 0.0  # m along the trail where the overtake ends
    rest_until: float = -1.0  # s; resting while the time is before this

    @property
    def is_leader(self) -> bool:
        return self.id == LEADER_ID


@dataclass(frozen=True)
class Robot:
    """The robot as the people see it: on the trail, and its speed along it."""

    s: float  # m along the trail
    d: float  # m to the left of the trail
    v: float  # m/s along the trail


@dataclass
class Order:
    """What the scenario wants the leader to do now."""

    stop: bool = False
    backtrack_to: float | None = None  # m along the trail
    backtrack_side: int = 1


@dataclass
class Team:
    trail: Trail
    people: list[Person]
    rng: np.random.Generator
    leader_speed: float  # m/s, the base
    route_end: float  # m along the trail
    steps: int = 0
    _speed_factor: float = 1.0
    _speed_target: float = 1.0
    _next_speed_change: float = 0.0
    _lateral_changes: dict = field(default_factory=dict)
    _robot_slow_since: dict = field(default_factory=dict)  # member id: s
    robot: Robot | None = None  # set by step

    @property
    def leader(self) -> Person:
        return self.people[0]

    @property
    def members(self) -> list[Person]:
        return self.people[1:]

    @property
    def time(self) -> float:
        """s since the start, warm-up included; counted in steps, so it does not drift."""
        return self.steps * DT

    @property
    def moving_time(self) -> float:
        """s since the warm-up ended; negative during it."""
        return self.time - WARMUP

    def person(self, pid: int) -> Person:
        return next(p for p in self.people if p.id == pid)

    def last_member(self) -> Person:
        return min(self.members, key=lambda p: p.s)

    def step(self, order: Order | None = None, robot: Robot | None = None) -> None:
        """Advance by DT. order comes from the scenario; robot is None when unknown."""
        warming_up = self.moving_time < -1e-9  # judged at the start of the step
        self.steps += 1
        self.robot = robot if robot is not None and abs(robot.d) <= ROBOT_ON_TRAIL else None
        if warming_up:
            return
        order = order or Order()
        self._step_leader(order)
        for member in self.members:
            self._step_member(member)
        for person in self.people:
            self._step_lateral(person)
        self._repel()

    def positions(self) -> np.ndarray:
        """World (x, y) of everyone, in the order of people."""
        s = np.array([p.s for p in self.people])
        d = np.array([p.d for p in self.people])
        return self.trail.point(s, d)

    # The leader.

    def _step_leader(self, order: Order) -> None:
        leader = self.leader
        if self.time >= self._next_speed_change:
            self._speed_target = 1.0 + self.rng.uniform(-LEADER_SPEED_CHANGE,
                                                        LEADER_SPEED_CHANGE)
            self._next_speed_change = self.time + LEADER_SPEED_PERIOD
        # First-order approach to the target, 5 s time constant: smooth, and within range.
        self._speed_factor += (self._speed_target - self._speed_factor) * DT / 5.0

        gap_to_last = leader.s - self.last_member().s
        if leader.state == State.WAITING:
            waiting = gap_to_last > TEAM_RESUME
        else:
            # Start stopping a braking distance early, so the span never exceeds TEAM_SPAN.
            braking = max(leader.v, 0.0) ** 2 / (2.0 * ACCELERATION) + DT * max(leader.v, 0.0)
            waiting = gap_to_last > TEAM_SPAN - braking - 0.05

        if order.backtrack_to is not None and leader.s > order.backtrack_to:
            leader.state = State.BACKTRACKING
            # Brake to stop at the turning point instead of overshooting it.
            back = max(-leader.v, 0.0)
            stopping = back ** 2 / (2.0 * ACCELERATION) + DT * back
            target = -self.leader_speed if leader.s - stopping > order.backtrack_to else 0.0
            leader.lateral_target = order.backtrack_side * PASS_OFFSET
        elif order.stop or leader.s >= self.route_end:
            leader.state = State.STOPPED
            target = 0.0
        elif waiting:
            leader.state = State.WAITING
            target = 0.0
        else:
            if leader.state == State.BACKTRACKING:
                leader.lateral_target = 0.0
            leader.state = State.WALKING
            target = self.leader_speed * self._speed_factor
        leader.v = _approach(leader.v, target)
        leader.s = min(leader.s + leader.v * DT, self.route_end)

    # Members.

    def _step_member(self, member: Person) -> None:
        if member.rest_until > self.moving_time:
            member.state = State.RESTING
            target = 0.0
        elif member.overtake_side and member.s < min(member.overtake_until,
                                                     self.leader.s - OVERTAKE_BEHIND_LEADER):
            member.state = State.OVERTAKING
            target = MEMBER_MAX_SPEED
        else:
            if member.overtake_side:  # the overtake has just ended
                member.overtake_side = 0
                member.lateral_target = 0.0
            member.state = State.WALKING
            target = self._follow_speed(member)
        member.v = _approach(member.v, target)
        member.s = float(np.clip(member.s + member.v * DT, 0.0, self.trail.length))

    def _follow_speed(self, member: Person) -> float:
        ahead = [p for p in self.people
                 if p is not member and p.state != State.RESTING and p.s > member.s]
        if not ahead:
            return 0.0
        ref = min(ahead, key=lambda p: p.s)
        speed = max(ref.v, 0.0) + FOLLOW_GAIN * (ref.s - member.s - member.gap)
        robot = self.robot
        if robot is not None and member.s < robot.s < ref.s:
            if robot.v < max(ref.v, 0.0) - ROBOT_SLOWER:
                since = self._robot_slow_since.setdefault(member.id, self.time)
            else:
                self._robot_slow_since.pop(member.id, None)
                since = self.time
            if self.time - since < ROBOT_PATIENCE:
                speed = min(speed, max(robot.v, 0.0)
                            + FOLLOW_GAIN * (robot.s - member.s - ROBOT_KEEP))
        else:
            self._robot_slow_since.pop(member.id, None)
        return float(np.clip(speed, 0.0, MEMBER_MAX_SPEED))

    # Sideways.

    def _step_lateral(self, person: Person) -> None:
        passing = self._pass_target(person)
        if passing is not None:
            target = passing
        elif person.overtake_side or person.state == State.BACKTRACKING:
            target = person.lateral_target
        elif abs(person.v) < 0.05:
            target = person.d  # someone standing does not drift
        else:
            due = self._lateral_changes.get(person.id, 0.0)
            if self.time >= due:
                person.lateral_target = self.rng.uniform(-LATERAL_DRIFT, LATERAL_DRIFT)
                self._lateral_changes[person.id] = self.time + LATERAL_PERIOD * \
                    self.rng.uniform(0.5, 1.5)
            target = person.lateral_target
        step = (LATERAL_SPEED if passing is None else PASS_LATERAL_SPEED) * DT
        move = float(np.clip(target - person.d, -step, step))
        if self._side_blocked(person, move):
            move = 0.0
        person.d = float(np.clip(person.d + move, -MAX_OFFSET, MAX_OFFSET))

    def _obstacles(self, person: Person):
        """(s, d, v, resting, robot) of everyone else, and of the robot."""
        for other in self.people:
            if other is not person:
                yield other.s, other.d, other.v, other.state == State.RESTING, False
        if self.robot is not None:
            yield self.robot.s, self.robot.d, self.robot.v, False, True

    def _side_blocked(self, person: Person, move: float) -> bool:
        """Whether someone, or the robot, alongside is in the way of a sideways move."""
        if move == 0.0:
            return False
        for other_s, other_d, _, _, robot in self._obstacles(person):
            beside = abs(other_s - person.s) < PASS_BEYOND
            gap = other_d - person.d
            offset = ROBOT_PASS_OFFSET if robot else PASS_OFFSET
            if beside and np.sign(gap) == np.sign(move) and abs(gap) < offset + 0.1:
                return True
        return False

    def _pass_target(self, person: Person) -> float | None:
        """The offset that passes the slower people, and the robot, in the way, or None.
        Anyone passes the robot, as someone resting, once they would reach it within
        ROBOT_PASS_TIME s or are gaining on it within ROBOT_PASS_GAP m, and until
        PASS_BEYOND m past it. With several in the way, the offset clears them all on
        the side taken."""
        if abs(person.v) < 0.05:
            return None
        direction = np.sign(person.v)
        in_way = []  # (their offset, how far to the side to pass them)
        for other_s, other_d, other_v, resting, robot in self._obstacles(person):
            if not (person.is_leader or person.overtake_side or resting or robot):
                continue  # a member stays behind the person it follows
            ahead = (other_s - person.s) * direction
            closing = (person.v - other_v) * direction
            if robot:
                gap = ahead - ROBOT_CONTACT
                slower = gap < 0.0 or (closing > 0.0 and gap < ROBOT_PASS_GAP) or \
                    (closing > 0.05 and gap < ROBOT_PASS_TIME * closing)
            else:
                slower = closing > 0.05
            offset = ROBOT_PASS_OFFSET if robot else PASS_OFFSET
            if -PASS_BEYOND < ahead < PASS_AHEAD and slower \
                    and abs(other_d - person.d) < offset + 0.1:
                in_way.append((other_d, offset))
        if not in_way:
            return None
        left = max(d + offset for d, offset in in_way)
        right = min(d - offset for d, offset in in_way)
        if person.overtake_side:
            target = left if person.overtake_side > 0 else right
        elif person.state == State.BACKTRACKING:
            target = left if person.lateral_target >= 0.0 else right
        else:
            # The shorter sideways move, keeping within MAX_OFFSET; about even, toward the
            # trail's center. With one person in the way: the side already taken if more
            # than 0.2 m off their line, else toward the center.
            def cost(t):
                return abs(t - person.d) + 10.0 * max(abs(t) - MAX_OFFSET, 0.0)
            if abs(cost(left) - cost(right)) <= 0.4 + 1e-9:
                target = left if abs(left) < abs(right) else right
            else:
                target = left if cost(left) < cost(right) else right
        return float(np.clip(target, -MAX_OFFSET, MAX_OFFSET))

    def _repel(self) -> None:
        n = len(self.people)
        for i in range(n):
            for j in range(i + 1, n):
                a, b = self.people[i], self.people[j]
                ds, dd = b.s - a.s, b.d - a.d
                dist = float(np.hypot(ds, dd))
                if dist >= MIN_SEPARATION:
                    continue
                if dist < 1e-6:
                    ds, dd, dist = 0.0, 1.0, 1.0
                push = REPULSION * (MIN_SEPARATION - dist) / 2.0
                a.s -= push * ds / dist
                a.d = float(np.clip(a.d - push * dd / dist, -MAX_OFFSET, MAX_OFFSET))
                b.s += push * ds / dist
                b.d = float(np.clip(b.d + push * dd / dist, -MAX_OFFSET, MAX_OFFSET))


def _approach(v: float, target: float) -> float:
    step = ACCELERATION * DT
    return float(v + np.clip(target - v, -step, step))
