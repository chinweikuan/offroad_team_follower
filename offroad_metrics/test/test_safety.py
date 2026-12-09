"""Safety metrics on small hand-made episodes."""

import math

import numpy as np
import pytest
from offroad_safety.safety_filter import Cause

from offroad_metrics.episode import Episode
from offroad_metrics.safety import (
    gaps, intervention_stretches, min_robot_caused_gap, robot_caused_close, safety_metrics)

DT = 0.1
AHEAD = 0.35 + 0.25  # m between centers where a person ahead touches the robot


def episode(robot_x, people_x, people_y=0.0, yaw=0.0, cause=None):
    """The robot on the x axis facing yaw, a row every DT s. people_x: one person's x
    (a number or one per row), or a list of them; people_y: one y for everyone or a list."""
    robot_x = np.asarray(robot_x, dtype=float)
    n = len(robot_x)
    xs = people_x if isinstance(people_x, list) else [people_x]
    ys = people_y if isinstance(people_y, list) else [people_y] * len(xs)
    px = np.stack([np.broadcast_to(np.asarray(x, dtype=float), (n,)) for x in xs], axis=1)
    py = np.stack([np.full(n, float(y)) for y in ys], axis=1)
    pose = np.stack([robot_x, np.zeros(n), np.full(n, yaw)], axis=1)
    m = px.shape[1]
    return Episode(
        time=np.arange(n) * DT, robot_s=robot_x, robot_speed=np.zeros(n),
        people_s=np.zeros((n, m)), people_state=np.ones((n, m), dtype=np.uint8), leader=0,
        robot_pose=pose, people_xy=np.stack([px, py], axis=2),
        filter_cause=np.zeros(n, dtype=np.uint8) if cause is None
        else np.asarray(cause, dtype=np.uint8))


def test_distances_are_body_to_body_with_the_robot_heading():
    ahead = episode([0.0], 1.0)
    beside = episode([0.0], 0.0, people_y=1.0)
    turned = episode([0.0], 1.0, yaw=math.pi / 2)
    assert gaps(ahead)[0, 0] == pytest.approx(1.0 - 0.35 - 0.25)
    assert gaps(beside)[0, 0] == pytest.approx(1.0 - 0.26 - 0.25)
    assert gaps(turned)[0, 0] == pytest.approx(1.0 - 0.26 - 0.25)


def test_a_robot_driving_up_to_someone_counts():
    # Drives at 0.5 m/s toward a person standing 3 m ahead, stops 0.3 m from them.
    robot = np.r_[np.arange(0.0, 3.0 - AHEAD - 0.3, 0.05), np.full(20, 3.0 - AHEAD - 0.3)]
    ep = episode(robot, 3.0)
    assert min_robot_caused_gap(ep) == pytest.approx(0.3, abs=0.06)


def test_someone_walking_up_to_a_standing_robot_does_not():
    person = np.r_[np.linspace(3.0, AHEAD + 0.1, 40), np.full(20, AHEAD + 0.1)]
    ep = episode(np.zeros(60), [person])
    assert math.isnan(min_robot_caused_gap(ep))
    assert safety_metrics(ep)['min_gap'] == pytest.approx(0.1)
    assert not robot_caused_close(ep).any()


def test_time_close_counts_the_whole_stretch_the_robot_started():
    # Drives 1 m/s up to 1.0 m from a person, then stands there for 30 s.
    stop = 4.0 - AHEAD - 1.0
    robot = np.r_[np.arange(0.0, stop, 0.1), np.full(300, stop)]
    ep = episode(robot, 4.0)
    close = robot_caused_close(ep)
    assert close[-1]  # still counted while standing
    assert safety_metrics(ep)['robot_caused_close_s'] == pytest.approx(30.6, abs=0.15)


def test_close_time_counts_from_the_robot_closing_in_within_the_stretch():
    # Already within 1.5 m at the start, nobody moving: not the robot's.
    ep = episode(np.zeros(50), [np.full(50, 1.5), np.full(50, -1.5)])
    assert not robot_caused_close(ep).any()
    # A person walks up to 1.0 m and stays; 2 s later the robot closes in to 0.5 m and
    # stands. Counted from the robot's move on (S2 100004 of the trail method followed a
    # member within 1.5 m for 240 s after they met standing still).
    person = np.r_[np.linspace(5.0, AHEAD + 1.0, 30), np.full(120, AHEAD + 1.0)]
    robot = np.r_[np.zeros(50), np.linspace(0.0, 0.5, 10), np.full(90, 0.5)]
    close = robot_caused_close(episode(robot, [person]))
    assert not close[:51].any() and close[51:].all()


def test_close_rows_count_once():
    # The robot drives up to two people side by side: both close at once count once.
    stop = 4.0 - AHEAD - 1.0
    robot = np.r_[np.arange(0.0, stop, 0.1), np.full(50, stop)]
    one = safety_metrics(episode(robot, 4.0))['robot_caused_close_s']
    two = safety_metrics(episode(robot, [4.0, 4.0], people_y=[0.1, -0.1]))
    assert one > 5.0 and two['robot_caused_close_s'] == pytest.approx(one)


def test_interventions_merge_within_the_filter_horizon():
    p, t, o = int(Cause.PEOPLE), int(Cause.TERRAIN), 0
    cause = [p] * 5 + [o] * 5 + [p] * 5 + [o] * 20 + [p] * 3 + [t] * 4 + [o] * 3
    ep = episode(np.zeros(len(cause)), 10.0, cause=cause)
    assert len(intervention_stretches(ep, Cause.PEOPLE)) == 2  # 0.6 s apart: one
    m = safety_metrics(ep)
    assert (m['people_interventions'], m['terrain_interventions']) == (2, 1)
    assert m['people_intervention_s'] == pytest.approx(1.3)
    assert m['terrain_intervention_s'] == pytest.approx(0.4)
