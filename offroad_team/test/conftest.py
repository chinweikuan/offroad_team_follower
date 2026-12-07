"""Shared fixtures: the real trail, and episodes run with a stand-in robot.

colcon runs the packages' tests in parallel, and other packages start Gazebo worlds of
the same name. This package's launch tests get their own ROS domain and Gazebo
partition, so that clocks, services and poses do not mix. The launched processes
inherit both.
"""

import os
from dataclasses import dataclass, field

import numpy as np
import pytest
from offroad_worlds.dem import DemTerrain

from offroad_team.episode import Episode, make_episode
from offroad_team.trail import Trail

ROBOT_SPEED = 0.8  # m/s, the stand-in robot's top speed

os.environ['ROS_DOMAIN_ID'] = '61'
os.environ['GZ_PARTITION'] = 'offroad_team_test'


@pytest.fixture(scope='session')
def trail() -> Trail:
    return Trail(DemTerrain().trail)


@dataclass
class Run:
    """What happened in an episode, one row per step after the warm-up."""

    episode: Episode
    time: list = field(default_factory=list)  # s after the warm-up
    s: list = field(default_factory=list)  # per step, everyone's s in people order
    d: list = field(default_factory=list)
    v: list = field(default_factory=list)
    state: list = field(default_factory=list)
    robot_s: list = field(default_factory=list)
    robot_d: list = field(default_factory=list)
    status: list = field(default_factory=list)  # the scenario's

    def array(self, name: str) -> np.ndarray:
        return np.asarray(getattr(self, name))

    def index(self, pid: int) -> int:
        return [p.id for p in self.episode.team.people].index(pid)


@pytest.fixture
def run(trail):
    """run(scenario, seed, robot='slot', duration=240) -> Run.

    robot: 'slot' keeps the robot at its start distance behind the leader, as a follower
    in the middle of the team would; a number holds it at that s, and (s, d) at that s and
    offset; None hides it.
    """

    def _run(scenario: str, seed: int, robot='slot', duration: float = 240.0) -> Run:
        episode = make_episode(trail, scenario, seed)
        team = episode.team
        robot_s, robot_d = episode.robot_start.s, 0.0
        behind_leader = team.leader.s - robot_s
        out = Run(episode)
        while team.moving_time < duration:
            if robot == 'slot':
                step = ROBOT_SPEED * 0.1
                robot_s += float(np.clip(team.leader.s - behind_leader - robot_s, -step, step))
            elif robot is not None:
                robot_s, robot_d = (robot if isinstance(robot, tuple) else (robot, 0.0))
            episode.step(None if robot is None else tuple(trail.point(robot_s, robot_d)))
            if team.moving_time > 0.0:
                out.time.append(team.moving_time)
                out.s.append([p.s for p in team.people])
                out.d.append([p.d for p in team.people])
                out.v.append([p.v for p in team.people])
                out.state.append([int(p.state) for p in team.people])
                out.robot_s.append(robot_s)
                out.robot_d.append(robot_d)
                out.status.append(int(episode.scenario.status))
        return out

    return _run


def min_distance(run: Run) -> float:
    """The smallest distance between any two people, in (s, d)."""
    s, d = run.array('s'), run.array('d')
    gaps = np.hypot(s[:, :, None] - s[:, None, :], d[:, :, None] - d[:, None, :])
    n = s.shape[1]
    gaps[:, np.arange(n), np.arange(n)] = np.inf
    return float(gaps.min())


ROBOT_HALF_LENGTH, ROBOT_HALF_WIDTH = 0.35, 0.26  # m, the footprint
PERSON_RADIUS = 0.25  # m


def robot_gaps(run: Run) -> np.ndarray:
    """Body-to-body distance from the robot to each person, per row, in (s, d) with the
    robot along the trail; negative when they overlap."""
    s, d = run.array('s'), run.array('d')
    along = np.abs(s - run.array('robot_s')[:, None]) - ROBOT_HALF_LENGTH
    across = np.abs(d - run.array('robot_d')[:, None]) - ROBOT_HALF_WIDTH
    outside = np.hypot(np.maximum(along, 0.0), np.maximum(across, 0.0))
    return outside + np.minimum(np.maximum(along, across), 0.0) - PERSON_RADIUS


def person_caused_gaps(run: Run) -> np.ndarray:
    """robot_gaps for rows where the distance to the robot shrank and the person's own
    motion, with the robot held where it was, closed it faster than 0.05 m/s; NaN
    elsewhere. The stand-in robot ignores people and may drive into them itself, or past
    someone who then walks on behind it; that is not the people's doing."""
    gaps = robot_gaps(run)
    moved = Run(run.episode, s=run.s[1:], d=run.d[1:], robot_s=run.robot_s[:-1],
                robot_d=run.robot_d[:-1])
    dt = np.diff(run.array('time'))[:, None]
    own = (gaps[:-1] - robot_gaps(moved)) / dt
    return np.where((own > 0.05) & (gaps[1:] < gaps[:-1]), gaps[1:], np.nan)
