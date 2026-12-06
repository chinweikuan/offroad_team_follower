"""Scenario events (ADR 0012): what happens to the team, when and to whom.

Each scenario adds at most one event to normal travel. Its details are drawn from the
episode's seed when the scenario is made. The event's window opens WINDOW_OPEN seconds
after the warm-up and closes at WINDOW_CLOSE. Events of the leader start when the window
opens. Events of members start at the first moment in the window when a member fits,
judged from where the robot is (S4: someone behind it; S6: someone ahead of it). If no
one fits before the window closes, the event is not triggered.

Picking reads the robot's position; nothing else does. An overtake ends once the
member is past the person who was just ahead of the robot when it started, a team
member or the leader, so the people never follow the robot.
"""

from dataclasses import dataclass, field
from enum import IntEnum

import numpy as np

from offroad_team.team import MAX_OFFSET, Order, Person, State, Team

WINDOW_OPEN = (60.0, 90.0)  # s after the warm-up
WINDOW_CLOSE = 120.0
STOP_DURATION = (20.0, 60.0)  # s, S2
BACKTRACK_DISTANCE = (5.0, 15.0)  # m, S3
LAST_REST = (30.0, 90.0)  # s, S5: long enough for the team rule to stop the leader
AHEAD_REST = (20.0, 60.0)  # s, S6
OVERTAKE_OFFSET = (1.0, MAX_OFFSET)  # m to the side
OVERTAKE_PAST = 2.0  # m beyond the person passed
SECOND_OVERTAKE_DELAY = (0.0, 3.0)  # s, S7

SCENARIOS = ('S1', 'S2', 'S3', 'S4', 'S5', 'S6', 'S7', 'S8')
TEST_ONLY = ('S7', 'S8')
TRAIN_SEEDS = range(0, 10_000)
TEST_SEED_START = 100_000


class Status(IntEnum):
    """The event's progress. The values match offroad_msgs/TeamEvent."""

    NONE = 0  # the scenario has no event (S1, S8)
    PENDING = 1
    ACTIVE = 2
    DONE = 3
    NOT_TRIGGERED = 4


def split_of(seed: int) -> str:
    """'train' or 'test'; raises for seeds in neither range."""
    if seed in TRAIN_SEEDS:
        return 'train'
    if seed >= TEST_SEED_START:
        return 'test'
    raise ValueError(f'seed {seed} is in neither the training nor the testing range')


def check(name: str, seed: int) -> None:
    """Raise unless the scenario may run with this seed."""
    if name not in SCENARIOS:
        raise ValueError(f'unknown scenario {name}')
    if name in TEST_ONLY and split_of(seed) == 'train':
        raise ValueError(f'{name} is for testing only; seed {seed} is a training seed')


@dataclass
class Scenario:
    name: str
    rng: np.random.Generator
    status: Status = Status.NONE
    start_time: float = -1.0  # s after the warm-up
    person_ids: list[int] = field(default_factory=list)
    # Drawn when the scenario is made.
    window_open: float = 0.0
    duration: float = 0.0
    distance: float = 0.0
    sides: tuple = ()
    offsets: tuple = ()
    second_delay: float = 0.0
    # While the event runs.
    _until: float = 0.0
    _backtrack_to: float = 0.0
    _passing: dict = field(default_factory=dict)  # overtaker id -> id of the person passed
    _second: int | None = None

    def __post_init__(self):
        if self.name not in SCENARIOS:
            raise ValueError(f'unknown scenario {self.name}')
        if self.name in ('S1', 'S8'):
            return
        r = self.rng
        self.status = Status.PENDING
        self.window_open = r.uniform(*WINDOW_OPEN)
        self.duration = {'S2': r.uniform(*STOP_DURATION), 'S5': r.uniform(*LAST_REST),
                         'S6': r.uniform(*AHEAD_REST)}.get(self.name, 0.0)
        self.distance = r.uniform(*BACKTRACK_DISTANCE) if self.name == 'S3' else 0.0
        self.sides = tuple(int(r.choice([-1, 1])) for _ in range(2))
        self.offsets = tuple(r.uniform(*OVERTAKE_OFFSET) for _ in range(2))
        self.second_delay = r.uniform(*SECOND_OVERTAKE_DELAY) if self.name == 'S7' else 0.0

    def update(self, team: Team, robot_s: float | None) -> Order:
        """The leader's order for the next step; starts and ends the event."""
        t = team.moving_time
        if self.status == Status.PENDING and t >= self.window_open:
            if t > WINDOW_CLOSE:
                self.status = Status.NOT_TRIGGERED
            else:
                self._try_start(team, robot_s, t)
        if self.status != Status.ACTIVE:
            return Order()
        return self._run(team, t)

    def _try_start(self, team: Team, robot_s: float | None, t: float) -> None:
        name = self.name
        if name == 'S2':
            self._start(t, [team.leader.id])
            self._until = t + self.duration
        elif name == 'S3':
            self._start(t, [team.leader.id])
            self._backtrack_to = team.leader.s - self.distance
        elif name == 'S5':
            last = team.last_member()
            self._start(t, [last.id])
            last.rest_until = t + self.duration
        elif robot_s is None:
            return
        elif name == 'S6':
            ahead = [m for m in _free(team) if m.s > robot_s]
            if ahead:
                member = min(ahead, key=lambda m: m.s)
                self._start(t, [member.id])
                member.rest_until = t + self.duration
        elif name in ('S4', 'S7'):
            behind = sorted((m for m in _free(team) if m.s < robot_s), key=lambda m: -m.s)
            count = 1 if name == 'S4' else 2
            if len(behind) >= count:
                past = min((p for p in team.people if p.s > robot_s), key=lambda p: p.s)
                self._start(t, [m.id for m in behind[:count]])
                self._overtake(behind[0], past, 0)
                if count == 2:
                    self._second = behind[1].id
                    self._passing[behind[1].id] = past.id

    def _start(self, t: float, ids: list[int]) -> None:
        self.status = Status.ACTIVE
        self.start_time = t
        self.person_ids = ids

    def _overtake(self, member: Person, past: Person, k: int) -> None:
        member.overtake_side = self.sides[k]
        member.lateral_target = self.sides[k] * self.offsets[k]
        self._passing[member.id] = past.id
        member.overtake_until = past.s + OVERTAKE_PAST

    def _run(self, team: Team, t: float) -> Order:
        name = self.name
        if name == 'S2':
            if t < self._until:
                return Order(stop=True)
            self.status = Status.DONE
        elif name == 'S3':
            # Done once the leader is at the turning point; it brakes on the way there.
            if team.leader.s > self._backtrack_to + 0.1:
                return Order(backtrack_to=self._backtrack_to, backtrack_side=self.sides[0])
            self.status = Status.DONE
        elif name in ('S5', 'S6'):
            if t >= team.person(self.person_ids[0]).rest_until:
                self.status = Status.DONE
        else:  # S4, S7
            if self._second is not None and t >= self.start_time + self.second_delay:
                second = team.person(self._second)
                self._overtake(second, team.person(self._passing[second.id]), 1)
                self._second = None
            overtaking = False
            for pid, past_id in self._passing.items():
                member = team.person(pid)
                if member.overtake_side:
                    member.overtake_until = team.person(past_id).s + OVERTAKE_PAST
                    overtaking = True
            if not overtaking and self._second is None:
                self.status = Status.DONE
        return Order()


def _free(team: Team) -> list[Person]:
    """Members who are walking normally, free to be picked for an event."""
    return [m for m in team.members if m.state == State.WALKING and not m.overtake_side]
