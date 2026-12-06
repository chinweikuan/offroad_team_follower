"""The team: a leader and members walking along the trail (ADR 0012), without ROS.

Each person has s, the distance along the trail, and d, the offset to its left. Every
step of DT seconds:

- the leader walks at a base speed with small, smooth changes, and stops, backtracks or
  waits when the scenario or the team rule says so;
- each member keeps its own gap to the nearest person ahead who is not resting, up to
  MEMBER_MAX_SPEED, and stops when nobody is ahead;
- the leader, an overtaking member, or a member coming up on someone resting, steps
  aside to pass a slower person within PASS_AHEAD m ahead, until PASS_BEYOND m past them;
  members otherwise stay behind the person they follow;
- the offset drifts slowly within LATERAL_DRIFT m of the trail's center, but nobody
  steps sideways into someone alongside;
- a weak repulsion pushes apart any two people closer than MIN_SEPARATION m.

Nobody moves during the first WARMUP seconds (ADR 0013). The robot is not part of the
team: its position is only passed to the scenario, which uses it to pick people for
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
LATERAL_SPEED = 0.4  # m/s, how fast anyone moves sideways
PASS_AHEAD = 4.0  # m along the trail: a slower person this close ahead is passed
PASS_BEYOND = 1.0  # m: the pass lasts until this far past them
PASS_OFFSET = 1.0  # m to the side of the person passed
MAX_OFFSET = 1.5  # m, never farther from the trail's center
MIN_SEPARATION = 0.8  # m between centers: two radii of 0.25 m and a margin
REPULSION = 0.5  # fraction of the overlap removed per step
TEAM_SPAN = 30.0  # m, the leader waits when the last member is farther behind
TEAM_RESUME = 25.0  # m, and walks on once the last member is this close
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

    def step(self, order: Order | None = None) -> None:
        """Advance by DT. order comes from the scenario."""
        warming_up = self.moving_time < -1e-9  # judged at the start of the step
        self.steps += 1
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
        step = LATERAL_SPEED * DT
        move = float(np.clip(target - person.d, -step, step))
        if self._side_blocked(person, move):
            move = 0.0
        person.d = float(np.clip(person.d + move, -MAX_OFFSET, MAX_OFFSET))

    def _side_blocked(self, person: Person, move: float) -> bool:
        """Whether someone alongside is in the way of a sideways move."""
        if move == 0.0:
            return False
        for other in self.people:
            if other is person:
                continue
            beside = abs(other.s - person.s) < PASS_BEYOND
            gap = other.d - person.d
            if beside and np.sign(gap) == np.sign(move) and abs(gap) < PASS_OFFSET + 0.1:
                return True
        return False

    def _pass_target(self, person: Person) -> float | None:
        """The offset that passes a slower person in the way, or None."""
        if abs(person.v) < 0.05:
            return None
        direction = np.sign(person.v)
        for other in self.people:
            if other is person:
                continue
            if not (person.is_leader or person.overtake_side or other.state == State.RESTING):
                continue  # a member stays behind the person it follows
            ahead = (other.s - person.s) * direction
            slower = (person.v - other.v) * direction > 0.05
            if -PASS_BEYOND < ahead < PASS_AHEAD and slower \
                    and abs(other.d - person.d) < PASS_OFFSET + 0.1:
                if person.overtake_side:
                    side = person.overtake_side
                elif person.state == State.BACKTRACKING:
                    side = 1.0 if person.lateral_target >= 0.0 else -1.0
                elif abs(person.d - other.d) > 0.2:
                    side = np.sign(person.d - other.d)  # stay on the side already taken
                else:
                    side = -1.0 if other.d > 0.0 else 1.0  # toward the trail's center
                return float(np.clip(other.d + side * PASS_OFFSET, -MAX_OFFSET, MAX_OFFSET))
        return None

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
