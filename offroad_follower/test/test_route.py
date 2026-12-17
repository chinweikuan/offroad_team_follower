"""The route handed to the controller."""

import math

import numpy as np
import pytest

from offroad_follower.leader_mode import Mode
from offroad_follower.path import Breadcrumbs
from offroad_follower.plan import Plan
from offroad_follower.route import BLEND, STEP, route, stands, target

PATH = Breadcrumbs((0.0, 0.0), (100.0, 0.0))


def test_from_the_robot_to_the_target():
    poses = route(PATH, Plan(Mode.FOLLOW, 15.0, 0.6), 10.0, 0.0)
    assert poses[0] == pytest.approx([10.0, 0.0, 0.0])
    assert poses[-1] == pytest.approx([15.0, 0.0, 0.0])
    assert np.diff(poses[:, 0]) == pytest.approx(np.full(len(poses) - 1, STEP))


def test_blends_from_the_robot_beside_the_path_to_the_offset():
    poses = route(PATH, Plan(Mode.FOLLOW, 15.0, 0.6, offset=2.0), 10.0, -0.5)
    assert poses[0, 1] == pytest.approx(-0.5)
    at = np.searchsorted(poses[:, 0], 10.0 + BLEND - 1e-9)
    assert poses[at:, 1] == pytest.approx(np.full(len(poses) - at, 2.0))


def test_backing_up_still_faces_forward():
    poses = route(PATH, Plan(Mode.WAIT, 8.0, 0.8), 10.0, 0.0)
    assert poses[-1, 0] == pytest.approx(8.0)
    assert poses[:, 2] == pytest.approx(np.zeros(len(poses)))


def test_no_route_to_stand_still():
    assert route(PATH, Plan(Mode.STOP, 10.0, 0.0), 10.0, 0.0).shape == (0, 3)
    assert len(route(PATH, Plan(Mode.FOLLOW, 10.05, 0.5), 10.0, 0.0)) == 0
    assert len(route(PATH, Plan(Mode.FOLLOW, 15.0, 0.0), 10.0, 0.0)) == 0
    assert math.isfinite(route(PATH, Plan(Mode.FOLLOW, 10.2, 0.5), 10.0, 0.0)[-1, 0])


def test_stands_exactly_where_there_is_no_route():
    plans = (Plan(Mode.STOP, 10.0, 0.0), Plan(Mode.FOLLOW, 10.05, 0.5),
             Plan(Mode.FOLLOW, 15.0, 0.0), Plan(Mode.FOLLOW, 10.2, 0.5), Plan(Mode.WAIT, 9.0, 0.3))
    for plan in plans:
        assert stands(plan, 10.0) == (len(route(PATH, plan, 10.0, 0.0)) == 0)


def test_the_target_is_the_path_at_target_s_offset_to_its_left():
    assert target(PATH, Plan(Mode.FOLLOW, 15.0, 0.6, offset=2.0)) == pytest.approx([15.0, 2.0])
    poses = route(PATH, Plan(Mode.FOLLOW, 15.0, 0.6, offset=2.0), 10.0, 0.0)
    assert poses[-1, :2] == pytest.approx(target(PATH, Plan(Mode.FOLLOW, 15.0, 0.6, offset=2.0)))
