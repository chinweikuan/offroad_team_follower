"""The terrain part of the observation (ADR 0010), and the policy vector."""

import math

import numpy as np
import pytest
from offroad_msgs.msg import MemberObservation, Observation

from offroad_observation import vector
from offroad_observation.terrain_grid import (
    RESOLUTION, SAMPLES, SIZE, Costmap, ObservedMask, sample_points, terrain_channels,
)

FINE = 0.15  # m, the costmap's and terrain map's resolution


def costmap_around(x, y, size=12.0):
    """An all-free costmap of size x size m centered on (x, y)."""
    n = round(size / FINE)
    return Costmap(np.zeros((n, n), dtype=np.uint8), x - size / 2, y - size / 2, FINE)


def set_cost(costmap, x, y, cost):
    col = math.floor((x - costmap.origin_x) / FINE)
    row = math.floor((y - costmap.origin_y) / FINE)
    costmap.data[row, col] = cost


def all_seen(x, y, size=12.0):
    n = round(size / FINE)
    return ObservedMask(np.ones((n, n), dtype=bool), x, y, FINE)


def cell_of(forward, left):
    """The grid cell (i, j) holding a point at (forward, left) of the robot."""
    return (math.floor(forward / RESOLUTION + SIZE / 2),
            math.floor(left / RESOLUTION + SIZE / 2))


def test_cell_centers_follow_the_message_layout():
    points = sample_points(0.0, 0.0, 0.0)
    assert points.shape == (SIZE, SIZE, SAMPLES * SAMPLES, 2)
    centers = points.mean(axis=2)
    for i, j in [(0, 0), (3, 11), (15, 15)]:
        expected = ((i + 0.5 - SIZE / 2) * RESOLUTION, (j + 0.5 - SIZE / 2) * RESOLUTION)
        assert centers[i, j] == pytest.approx(expected)
    # The samples of one cell are evenly spaced, closer than 0.15 m / sqrt(2), and stay
    # inside it.
    xs = np.unique(np.round(points[8, 8, :, 0], 6))
    assert np.diff(xs) == pytest.approx([RESOLUTION / SAMPLES] * (SAMPLES - 1))
    assert RESOLUTION / SAMPLES < FINE / math.sqrt(2)
    assert xs.min() > 0.0 and xs.max() < RESOLUTION


@pytest.mark.parametrize('yaw', [0.0, math.pi / 2, 2.5])
def test_lethal_cell_ahead_shows_ahead_whatever_the_heading(yaw):
    x, y = 3.0, -2.0
    costmap = costmap_around(x, y)
    # 4 m ahead and 1 m to the left of the robot, in the world frame.
    set_cost(costmap, x + 4.0 * math.cos(yaw) - 1.0 * math.sin(yaw),
             y + 4.0 * math.sin(yaw) + 1.0 * math.cos(yaw), 254)
    cost, _ = terrain_channels(costmap, all_seen(x, y), x, y, yaw)
    # The fine cell lies within 0.21 m of the point, which is 0.25 m from the cell's edges.
    assert cost[cell_of(4.0, 1.0)] == 254
    assert np.count_nonzero(cost) == 1


@pytest.mark.parametrize('yaw', np.linspace(0.0, math.pi / 2, 13))
def test_no_fine_cell_slips_between_samples(yaw):
    """Every single lethal costmap cell shows up, at any heading."""
    costmap = costmap_around(0.0, 0.0)
    for col in range(20, 60, 3):
        for row in range(20, 60, 3):
            costmap.data[:, :] = 0
            costmap.data[row, col] = 254
            cost, _ = terrain_channels(costmap, all_seen(0.0, 0.0), 0.0, 0.0, yaw)
            assert cost.max() == 254, (row, col)


def test_highest_cost_in_a_cell_wins():
    costmap = costmap_around(0.0, 0.0)
    set_cost(costmap, 2.0, 0.1, 40)
    set_cost(costmap, 2.1, 0.2, 254)
    set_cost(costmap, 2.2, 0.3, 120)
    cost, _ = terrain_channels(costmap, all_seen(0.0, 0.0), 0.0, 0.0, 0.0)
    assert cost[cell_of(2.1, 0.2)] == 254


def test_seen_is_the_fraction_of_seen_points():
    observed = all_seen(0.0, 0.0)
    mask = observed.observed
    mask[:, :] = False
    # grid_map rows run along -x and columns along -y from (+6, +6): mark x > 0 seen.
    mask[:40, :] = True
    _, seen = terrain_channels(costmap_around(0.0, 0.0), observed, 0.0, 0.0, 0.0)
    assert seen[SIZE // 2:, :] == pytest.approx(1.0)  # ahead
    assert seen[:SIZE // 2, :] == pytest.approx(0.0)  # behind


def test_partly_seen_cell():
    observed = all_seen(0.0, 0.0)
    observed.observed[:, :] = False
    # Rows 37 and 38 cover x from 0.15 to 0.45 m. Cell i = 8 spans x from 0 to 0.75 m,
    # and 3 of its 8 sample rows (x = 0.23, 0.33, 0.42 m) fall in that range.
    observed.observed[37:39, :] = True
    _, seen = terrain_channels(costmap_around(0.0, 0.0), observed, 0.0, 0.0, 0.0)
    assert seen[8, 8] == pytest.approx(3 / 8)


def test_outside_the_maps_is_free_and_unseen():
    """The rotated grid reaches past the 12 x 12 m maps at its corners."""
    costmap = costmap_around(0.0, 0.0)
    costmap.data[:, :] = 254
    cost, seen = terrain_channels(costmap, all_seen(0.0, 0.0), 0.0, 0.0, math.pi / 4)
    assert cost[0, 0] == 0 and seen[0, 0] == 0.0  # a corner, 8.5 m away
    assert cost[8, 8] == 254 and seen[8, 8] == 1.0


def test_vector_layout():
    msg = Observation()
    msg.linear_velocity, msg.angular_velocity, msg.roll, msg.pitch = 0.5, -0.1, 0.02, 0.03
    msg.leader_x, msg.leader_y = 12.0, -1.0
    msg.members = [MemberObservation(id=1, detected=True, zone=2, x=8.0, y=1.0),
                   MemberObservation(id=2), MemberObservation(id=3, detected=True, zone=1,
                                                              x=-1.0, y=2.0)]
    cost = np.zeros(SIZE * SIZE, dtype=np.uint8)
    cost[5] = 254
    cost[6] = 127
    msg.terrain_cost = cost.tolist()
    msg.terrain_seen = [0.5] * (SIZE * SIZE)

    v = vector.from_message(msg)
    assert v.shape == (vector.length(3),) == (4 + 2 + 15 + 512,)
    assert v[:6] == pytest.approx([0.5, -0.1, 0.02, 0.03, 12.0, -1.0])
    assert v[6:21] == pytest.approx([1, 0, 1, 8.0, 1.0, 0, 0, 0, 0, 0, 1, 1, 0, -1.0, 2.0])
    terrain = v[21:]
    assert terrain[5] == 1.0 and terrain[6] == pytest.approx(0.5)
    assert terrain[SIZE * SIZE:] == pytest.approx(0.5)
