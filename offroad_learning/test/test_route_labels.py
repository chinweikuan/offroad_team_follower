"""The student's output: a route as 15 points from the robot, and back (ADR 0025)."""

import math

import numpy as np
import pytest

from offroad_learning.route_labels import (OUTPUTS, POINTS, SPACING, headings,
                                           in_robot_frame, label_of, points_of, recorded,
                                           route_from, to_odom)


def quarter_circle(radius=4.0, n=400):
    t = np.linspace(0.0, math.pi / 2, n)
    return np.column_stack([radius * np.sin(t), radius - radius * np.cos(t)])


def test_the_outputs():
    assert len(OUTPUTS) == 2 * POINTS + 1 == 31
    assert OUTPUTS[:2] == ('x1', 'y1') and OUTPUTS[-1] == 'speed'


def test_points_are_even_along_the_route_without_the_robot():
    route = np.column_stack([np.linspace(0.0, 6.0, 25), np.zeros(25)])
    points = points_of(route)
    assert points.shape == (POINTS, 2)
    assert points[:, 0] == pytest.approx(np.arange(1, POINTS + 1) * 6.0 / POINTS)
    assert points[-1] == pytest.approx([6.0, 0.0])


def test_route_from_points_starts_at_the_robot_every_spacing():
    route = route_from(points_of(np.array([[0.0, 0.0], [3.0, 0.0]])))
    assert route[0] == pytest.approx([0.0, 0.0]) and route[-1] == pytest.approx([3.0, 0.0])
    steps = np.linalg.norm(np.diff(route, axis=0), axis=1)
    assert steps[:-1] == pytest.approx(SPACING) and steps[-1] <= SPACING + 1e-9


def test_a_bend_through_the_points_stays_near_the_route():
    curve = quarter_circle()
    back = route_from(points_of(curve), spacing=0.005)
    distance = np.min(np.linalg.norm(curve[:, None] - back[None], axis=2), axis=1)
    assert distance.max() < 0.02      # chords of 0.42 m on a 4 m radius: 5.5 mm


def test_the_recorded_route_is_extended_to_its_length():
    # The recorder keeps every 0.25 m: a 1.1 m route to 1.0 m, and its length.
    kept = np.full((96, 2), np.nan)
    kept[:5, 0] = np.arange(5) * 0.25
    kept[:5, 1] = 0.0
    route = recorded(kept, 1.1)
    assert route[-1] == pytest.approx([1.1, 0.0])


def test_a_route_under_a_quarter_metre_has_no_direction():
    kept = np.full((96, 2), np.nan)
    kept[0] = (0.0, 0.0)
    assert recorded(kept, 0.2) is None
    assert label_of(kept, 0.2, (0.0, 0.0, 0.0)) is None


def test_the_label_is_in_the_robots_frame():
    # The robot at (10, 20) facing +y; its route 4 m straight ahead in odom.
    kept = np.full((96, 2), np.nan)
    kept[:17, 0] = 10.0
    kept[:17, 1] = 20.0 + np.arange(17) * 0.25
    label = label_of(kept, 4.0, (10.0, 20.0, math.pi / 2)).reshape(POINTS, 2)
    assert label[-1] == pytest.approx([4.0, 0.0], abs=1e-9)
    assert label[:, 1] == pytest.approx(np.zeros(POINTS), abs=1e-9)


def test_odom_and_the_robots_frame_round_trip():
    pose = (3.0, -2.0, 0.7)
    xy = np.array([[1.0, 2.0], [-4.0, 0.5]])
    assert to_odom(in_robot_frame(xy, pose), pose) == pytest.approx(xy)


def test_headings_face_along_each_segment_also_backward():
    route = np.array([[0.0, 0.0], [-1.0, 0.0], [-1.0, 1.0]])
    assert headings(route) == pytest.approx([math.pi, math.pi / 2, math.pi / 2])
