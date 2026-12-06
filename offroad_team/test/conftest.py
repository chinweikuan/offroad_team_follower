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
    status: list = field(default_factory=list)  # the scenario's

    def array(self, name: str) -> np.ndarray:
        return np.asarray(getattr(self, name))

    def index(self, pid: int) -> int:
        return [p.id for p in self.episode.team.people].index(pid)


@pytest.fixture
def run(trail):
    """run(scenario, seed, robot='slot', duration=240) -> Run.

    robot: 'slot' keeps the robot at its start distance behind the leader, as a follower
    in the middle of the team would; a number holds it at that s; None hides it.
    """

    def _run(scenario: str, seed: int, robot='slot', duration: float = 240.0) -> Run:
        episode = make_episode(trail, scenario, seed)
        team = episode.team
        robot_s = episode.robot_start.s
        behind_leader = team.leader.s - robot_s
        out = Run(episode)
        while team.moving_time < duration:
            if robot == 'slot':
                step = ROBOT_SPEED * 0.1
                robot_s += float(np.clip(team.leader.s - behind_leader - robot_s, -step, step))
            elif robot is not None:
                robot_s = float(robot)
            episode.step(None if robot is None else tuple(trail.point(robot_s)))
            if team.moving_time > 0.0:
                out.time.append(team.moving_time)
                out.s.append([p.s for p in team.people])
                out.d.append([p.d for p in team.people])
                out.v.append([p.v for p in team.people])
                out.state.append([int(p.state) for p in team.people])
                out.robot_s.append(robot_s)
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
