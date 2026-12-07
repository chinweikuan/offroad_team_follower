"""The safety filter without ROS (ADR 0014)."""

import math

import numpy as np
import pytest

from offroad_safety.safety_filter import (
    HALF_LENGTH, HALF_WIDTH, LETHAL, PERSON_GAP, PERSON_RADIUS, Cause, CostGrid, Detection,
    SafetyFilter, arc, body_gap,
)

RESOLUTION = 0.15


def grid(lethal=(), size=12.0, resolution=RESOLUTION) -> CostGrid:
    """A free costmap centered on the origin, with lethal cells around each (x, y)."""
    n = round(size / resolution)
    data = np.zeros((n, n), dtype=np.uint8)
    g = CostGrid(data, -size / 2, -size / 2, resolution)
    for x, y in lethal:
        row, col, _ = g.cells(np.asarray([x, y]))
        data[row, col] = LETHAL
    return g


def wall(x, half=1.0):
    """A line of lethal cells across the robot's path at x."""
    return [(x, y) for y in np.arange(-half, half + 1e-9, RESOLUTION / 2)]


ORIGIN = (0.0, 0.0, 0.0)
f = SafetyFilter()


def test_body_gap():
    poses = np.asarray([ORIGIN])
    # Ahead, beside, at a corner, and overlapping.
    gaps = body_gap(poses, np.asarray([1.0, 0.0, HALF_LENGTH + 0.3, 0.2]),
                    np.asarray([0.0, 1.0, HALF_WIDTH + 0.4, 0.0]))[0]
    assert gaps == pytest.approx([1.0 - HALF_LENGTH - PERSON_RADIUS,
                                  1.0 - HALF_WIDTH - PERSON_RADIUS,
                                  0.5 - PERSON_RADIUS,
                                  -(HALF_LENGTH - 0.2) - PERSON_RADIUS])


def test_arc_ends_where_a_turn_takes_it():
    pose = arc(0.0, 0.0, 0.0, 1.0, math.pi / 2, np.asarray([1.0]))[0]
    r = 1.0 / (math.pi / 2)
    assert pose == pytest.approx([r, r, math.pi / 2])


def test_free_ground_passes_unchanged():
    assert f(0.8, 0.3, ORIGIN, grid(), []) == (0.8, 0.3, Cause.NONE)


def test_slows_for_a_step_ahead_and_stops_at_it():
    """The wall's cells start at x = 0.9 m, 0.55 m ahead of the footprint: 0.5 m/s still
    fits in 1 s. Driven by the filter, the robot stops before the wall."""
    edge = 0.9
    g = grid(wall(edge + RESOLUTION / 2))
    result = f(1.0, 0.0, ORIGIN, g, [])
    assert result.cause == Cause.TERRAIN
    assert result.linear == pytest.approx(0.5) and result.angular == 0.0

    x = 0.0
    for _ in range(200):
        x += 0.1 * f(1.0, 0.0, (x, 0.0, 0.0), g, []).linear
    front = x + HALF_LENGTH
    assert edge - 0.1 < front < edge


def test_a_step_behind_does_not_matter():
    assert f(0.5, 0.0, ORIGIN, grid(wall(-HALF_LENGTH - 0.3)), []).cause == Cause.NONE


def test_reversing_toward_a_step_slows_too():
    result = f(-1.0, 0.0, ORIGIN, grid(wall(-HALF_LENGTH - 0.25)), [])
    assert result.cause == Cause.TERRAIN and -0.3 <= result.linear < 0.0


def test_turning_away_keeps_the_angular_velocity():
    g = grid(wall(HALF_LENGTH + 0.2))
    result = f(0.6, 1.0, ORIGIN, g, [])
    assert result.cause == Cause.TERRAIN
    assert result.angular == 1.0 and 0.0 <= result.linear < 0.6


def test_turning_in_place_into_a_wall_stops():
    """A rock just off the front left corner, in a fine costmap: turning left in place
    swings the corner into it, turning right swings it away."""
    g = grid([(0.325, 0.325)], resolution=0.05)
    assert f(0.0, 0.3, ORIGIN, g, []) == (0.0, 0.0, Cause.TERRAIN)
    assert f(0.0, -0.3, ORIGIN, g, []).cause == Cause.NONE


def test_lethal_cells_underneath_can_be_driven_out_of():
    """A person stood next to the robot, and the cells under it became lethal."""
    g = grid([(x, y) for x in (-0.2, 0.0, 0.2) for y in (-0.1, 0.1)])
    assert f(0.5, 0.0, ORIGIN, g, []).cause == Cause.NONE


def test_no_costmap_still_checks_people():
    near = [Detection(HALF_LENGTH + PERSON_RADIUS + 0.3, 0.0, near=True)]
    assert f(0.5, 0.0, ORIGIN, None, near).cause == Cause.PEOPLE


def person_ahead(gap, near=True):
    return Detection(HALF_LENGTH + PERSON_RADIUS + gap, 0.0, near)


def test_stops_short_of_a_person_ahead():
    result = f(1.0, 0.0, ORIGIN, grid(), [person_ahead(0.9)])
    assert result.cause == Cause.PEOPLE and result.linear == pytest.approx(0.4)
    # Driven by the filter, the robot comes no closer than 0.5 m.
    x = 0.0
    for _ in range(200):
        x += 0.1 * f(1.0, 0.0, (x, 0.0, 0.0), grid(), [person_ahead(0.9)]).linear
    gap = 0.9 - x
    assert PERSON_GAP - 0.01 < gap < PERSON_GAP + 0.1


def test_a_person_beside_the_path_does_not_stop_the_robot():
    beside = Detection(1.0, HALF_WIDTH + PERSON_RADIUS + 0.6, near=True)
    assert f(0.8, 0.0, ORIGIN, grid(), [beside]).cause == Cause.NONE


def test_moving_away_from_a_close_person_is_allowed():
    close = person_ahead(0.2)
    assert f(-0.5, 0.0, ORIGIN, grid(), [close]).cause == Cause.NONE
    assert f(0.5, 0.0, ORIGIN, grid(), [close]) == (0.0, 0.0, Cause.PEOPLE)


def test_a_person_walking_up_to_a_stopped_robot_is_not_a_hit():
    assert f(0.0, 0.0, ORIGIN, grid(), [person_ahead(0.1)]).cause == Cause.NONE


def test_turning_in_place_into_a_person_stops():
    beside = Detection(HALF_LENGTH - 0.05, HALF_WIDTH + PERSON_RADIUS + 0.2, near=True)
    assert f(0.0, 1.0, ORIGIN, grid(), [beside]) == (0.0, 0.0, Cause.PEOPLE)


def test_far_zone_people_are_left_to_the_costmap():
    assert f(1.0, 0.0, ORIGIN, grid(), [person_ahead(0.3, near=False)]).cause == Cause.NONE


def test_a_costmap_hit_near_a_person_counts_as_people():
    """A person in front shows up as lethal cells in the costmap."""
    x = HALF_LENGTH + 0.4
    cells = [(x, y) for y in (-0.1, 0.0, 0.1)]
    seen_far = Detection(x + PERSON_RADIUS, 0.0, near=False)
    assert f(1.0, 0.0, ORIGIN, grid(cells), [seen_far]).cause == Cause.PEOPLE
    somewhere_else = Detection(x, 3.0, near=False)
    assert f(1.0, 0.0, ORIGIN, grid(cells), [somewhere_else]).cause == Cause.TERRAIN


def test_the_earliest_hit_gives_the_cause():
    """A step 0.2 m ahead and a person farther on, more than 1 m from it: terrain."""
    g = grid(wall(HALF_LENGTH + 0.2))
    assert f(1.0, 0.0, ORIGIN, g, [person_ahead(1.3)]).cause == Cause.TERRAIN


@pytest.mark.parametrize('yaw', [0.3, 2.0, -2.5])
def test_the_pose_is_used(yaw):
    """The same wall ahead of a robot turned and placed elsewhere."""
    x0, y0 = 1.0, -2.0
    ahead = [(x0 + d * math.cos(yaw) - s * math.sin(yaw), y0 + d * math.sin(yaw) + s * math.cos(yaw))
             for d in (HALF_LENGTH + 0.3,) for s in np.arange(-0.6, 0.61, 0.05)]
    result = f(1.0, 0.0, (x0, y0, yaw), grid(ahead), [])
    assert result.cause == Cause.TERRAIN and result.linear <= 0.3


def test_parameters_are_checked():
    with pytest.raises(ValueError):
        SafetyFilter(horizon=1.0, step=0.0)
