"""The trail test method's pure pursuit."""

import math

import pytest

from offroad_episode.trail_node import steer


def test_a_point_straight_ahead_needs_no_turn():
    assert steer(0.0, 0.0, 0.0, 1.5, 0.0, 0.6) == 0.0


@pytest.mark.parametrize('yaw', [0.0, 1.0, -2.5])
def test_the_arc_passes_through_the_target(yaw):
    """Holding the speed and the angular velocity takes the robot through the target."""
    speed, ahead, left = 0.6, 1.2, 0.5
    tx = math.cos(yaw) * ahead - math.sin(yaw) * left
    ty = math.sin(yaw) * ahead + math.cos(yaw) * left
    w = steer(0.0, 0.0, yaw, tx, ty, speed)
    assert w > 0.0, 'a target on the left turns left'
    radius = speed / w
    # The circle through the robot, tangent to its heading, with this radius.
    cx, cy = -math.sin(yaw) * radius, math.cos(yaw) * radius
    assert math.hypot(tx - cx, ty - cy) == pytest.approx(radius)
