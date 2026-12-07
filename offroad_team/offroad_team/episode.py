"""An episode: the start layout, the team and the scenario, all from one seed.

Start (ADR 0013): the team stands in single file on the trail, each member at its own
gap behind the person ahead. The robot stands in one of those gaps, 10 to 20 m behind
the leader, at least ROBOT_CLEARANCE m from the people on either side, with at least one
member behind it: two in S7, and also one ahead in S6, which their events need. Gaps that
leave no such place are drawn again, which makes large gaps slightly more likely than the
uniform range. The members' IDs are shuffled along the
file, so that an ID says nothing about where its member walks. The leader starts
START_MARGIN m plus up to START_SPREAD m from the trail's start, so that the last
member is on the map.

Each step, the robot's position goes to the scenario, and to the team as its place on
the trail and its speed along it. The team node may take several steps with the same
position when it catches up with the clock, so the speed is measured between new
positions, at least ROBOT_SPEED_WINDOW s apart, and is zero once no new position has
come for ROBOT_STILL s.

The seed feeds three independent streams: the layout, the team's walking and the
scenario's event, so that changing one scenario's draws does not change the walking.
"""

from collections import deque
from dataclasses import dataclass, field

import numpy as np

from offroad_team import scenarios
from offroad_team.scenarios import Scenario
from offroad_team.team import (
    GAP, LEADER_ID, LEADER_SPEED, LATERAL_DRIFT, MEMBER_IDS, ROUTE_END_MARGIN, Person,
    Robot, Team,
)
from offroad_team.trail import Trail

ROBOT_BEHIND_LEADER = (10.0, 20.0)  # m
ROBOT_CLEARANCE = 1.75  # m along the trail to the people on either side
START_MARGIN = 5.0  # m from the trail's start to the last member
START_SPREAD = 20.0  # m
ROBOT_SPEED_WINDOW = 0.5  # s
ROBOT_STILL = 1.0  # s
# Members needed (ahead of the robot, behind it) at the start, so that the event can
# happen: S7 overtakes the robot with two members. S6 rests someone ahead of the robot;
# with the current ranges every layout has one, and the entry guards against changes.
NEEDED = {'S6': (1, 1), 'S7': (0, 2)}


@dataclass(frozen=True)
class RobotStart:
    x: float
    y: float
    yaw: float
    s: float  # m along the trail


@dataclass
class Episode:
    trail: Trail
    team: Team
    scenario: Scenario
    seed: int
    robot_start: RobotStart
    _robot_track: deque = field(default_factory=deque)  # (time, s) of new positions

    def step(self, robot_xy: tuple[float, float] | None) -> None:
        """Advance the team by one step. robot_xy: the robot's position, if known."""
        robot = None if robot_xy is None else self._robot(*robot_xy)
        order = self.scenario.update(self.team, None if robot is None else robot.s)
        self.team.step(order, robot)

    def _robot(self, x: float, y: float) -> Robot:
        s, d = self.trail.project(x, y)
        track, now = self._robot_track, self.team.time
        if not track or s != track[-1][1]:
            track.append((now, s))
        last = track[-1][0]
        while len(track) > 2 and last - track[1][0] >= ROBOT_SPEED_WINDOW - 1e-9:
            track.popleft()
        then, s_then = track[0]
        if now - last > ROBOT_STILL or last - then < 1e-9:
            v = 0.0
        else:
            v = (s - s_then) / (last - then)
        return Robot(float(s), float(d), float(v))


def make_episode(trail: Trail, scenario: str, seed: int) -> Episode:
    scenarios.check(scenario, seed)
    layout_rng, team_rng, event_rng = (
        np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(3))

    ahead, behind = NEEDED.get(scenario, (0, 1))
    gaps, robot_rel = _draw_file(layout_rng, ahead, behind)
    span = float(np.sum(gaps))
    leader_s = START_MARGIN + span + layout_rng.uniform(0.0, START_SPREAD)
    ids = [int(i) for i in layout_rng.permutation(MEMBER_IDS)]
    people = [Person(LEADER_ID, leader_s, layout_rng.uniform(-LATERAL_DRIFT, LATERAL_DRIFT))]
    behind = 0.0
    for pid, gap in zip(ids, gaps):
        behind += gap
        people.append(Person(pid, leader_s - behind,
                             layout_rng.uniform(-LATERAL_DRIFT, LATERAL_DRIFT), gap=gap))
    for person in people:
        person.lateral_target = person.d

    robot_s = leader_s - robot_rel
    x, y = trail.point(robot_s)
    robot = RobotStart(float(x), float(y), float(trail.heading(robot_s)), float(robot_s))

    team = Team(trail, people, team_rng, leader_speed=layout_rng.uniform(*LEADER_SPEED),
                route_end=trail.length - ROUTE_END_MARGIN)
    return Episode(trail, team, Scenario(scenario, event_rng), seed, robot)


def _draw_file(rng: np.random.Generator, ahead: int, behind: int) -> tuple[np.ndarray, float]:
    """Members' gaps in file order, and the robot's distance behind the leader, with at
    least `ahead` members between the leader and the robot and `behind` behind it."""
    for _ in range(1000):
        gaps = rng.uniform(*GAP, size=len(MEMBER_IDS))
        back = np.concatenate([[0.0], np.cumsum(gaps)])  # m behind the leader, in file order
        # The gap after person k (0 is the leader) leaves k members ahead of the robot.
        intervals = []
        for k in range(ahead, len(MEMBER_IDS) + 1 - behind):
            lo = max(back[k] + ROBOT_CLEARANCE, ROBOT_BEHIND_LEADER[0])
            hi = min(back[k + 1] - ROBOT_CLEARANCE, ROBOT_BEHIND_LEADER[1])
            if hi > lo:
                intervals.append((lo, hi))
        if intervals:
            # Uniform over the allowed places, whichever gap they are in.
            widths = np.array([hi - lo for lo, hi in intervals])
            k = rng.choice(len(intervals), p=widths / widths.sum())
            return gaps, float(rng.uniform(*intervals[k]))
    raise RuntimeError('no start layout found')  # practically impossible
