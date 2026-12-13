"""The leader's path in the observation: the baseline's own path, in the robot's frame."""

import math

import numpy as np
import pytest
from offroad_follower.baseline import BaselineInputs
from offroad_follower.path import KEEP_BEHIND

from offroad_observation.leader_path import LeaderPath, relative


def walk(steps=400, dt=0.1):
    """The robot driving along x at 0.5 m/s, turning gently; the leader 12 m ahead and
    walking a bend; one member between them. (time, robot, leader, detections)."""
    for k in range(steps):
        t = k * dt
        robot = (0.5 * t, 0.2 * math.sin(0.05 * t), 0.05 * math.cos(0.05 * t))
        leader = (12.0 + 0.6 * t, 3.0 * math.sin(0.04 * t))
        member = (6.0 + 0.55 * t, 1.5 * math.sin(0.04 * t))
        yield t, robot, leader, {2: member}


def test_the_same_path_as_the_baseline_s_in_the_robot_s_frame():
    baseline, ours = BaselineInputs(), LeaderPath()
    for t, robot, leader, seen in walk():
        expected = relative(baseline.view(t, robot, leader, seen).path.xy, robot)
        np.testing.assert_allclose(ours.update(robot, leader, seen), expected, atol=1e-9)


def test_from_behind_the_robot_to_the_leader():
    path = None
    ours = LeaderPath()
    for _, robot, leader, seen in walk():
        path = ours.update(robot, leader, seen)
    # The robot at the origin: the path starts about KEEP_BEHIND behind and ends within a
    # breadcrumb of the leader, its points at most about 1 m apart.
    assert -KEEP_BEHIND - 1.5 < path[0, 0] < -KEEP_BEHIND + 1.5
    leader = relative(np.array([leader]), robot)[0]
    assert np.hypot(*(path[-1] - leader)) < 1.5
    assert np.all(np.hypot(*np.diff(path, axis=0).T) < 1.0 + 1e-6 + 0.6 * 0.1)


def test_a_new_episode_starts_the_path_again():
    ours = LeaderPath()
    for _, robot, leader, seen in walk(200):
        ours.update(robot, leader, seen)
    ours.reset()
    fresh = LeaderPath()
    robot, leader, seen = (50.0, 0.0, 0.0), (65.0, 0.0), {}
    np.testing.assert_allclose(ours.update(robot, leader, seen),
                               fresh.update(robot, leader, seen))


def test_relative_turns_with_the_robot():
    # Facing +y from (1, 2): a point 3 m further along +y is 3 m ahead; one at +x, right.
    out = relative(np.array([[1.0, 5.0], [2.0, 2.0]]), (1.0, 2.0, math.pi / 2))
    assert out == pytest.approx(np.array([[3.0, 0.0], [0.0, -1.0]]), abs=1e-12)
