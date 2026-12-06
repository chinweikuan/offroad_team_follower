"""The trail as a smooth curve."""

import math

import numpy as np
import pytest

from offroad_team.trail import Trail


def test_straight_line():
    trail = Trail([[0.0, 0.0], [10.0, 0.0]])
    assert trail.length == pytest.approx(10.0)
    assert trail.point(4.0, 1.5) == pytest.approx([4.0, 1.5])  # d is to the left
    assert trail.heading(4.0) == pytest.approx(0.0)
    assert trail.project(4.0, -1.5) == pytest.approx((4.0, -1.5))
    # s is clamped to the trail.
    assert trail.point(-3.0) == pytest.approx([0.0, 0.0])
    assert trail.point(30.0) == pytest.approx([10.0, 0.0])


def test_offsets_do_not_jump_at_a_bend():
    """A 30 degree bend in a polyline: a walker 1.5 m to the side moves smoothly past it."""
    bend = math.radians(30.0)
    first = [[float(x), 0.0] for x in range(11)]
    second = [[10.0 + k * math.cos(bend), k * math.sin(bend)] for k in range(1, 11)]
    trail = Trail(first + second)
    s = np.arange(0.0, trail.length, 0.1)
    xy = trail.point(s, 1.5)
    steps = np.hypot(*np.diff(xy, axis=0).T)
    # Every 0.1 m along the trail moves the walker between 0.07 and 0.13 m; the raw
    # polyline's normal would jump about 0.78 m at the bend.
    assert steps.max() < 0.13 and steps.min() > 0.07


def test_real_trail_round_trip(trail):
    assert 190.0 < trail.length < 197.0
    rng = np.random.default_rng(0)
    for _ in range(200):
        s, d = rng.uniform(1.0, trail.length - 1.0), rng.uniform(-1.5, 1.5)
        x, y = trail.point(s, d)
        assert trail.project(x, y) == pytest.approx((s, d), abs=0.05)


def test_smoothing_stays_close_to_the_line(trail):
    from offroad_worlds.dem import DemTerrain

    # Distance from each OpenStreetMap point to the smoothed line.
    raw = DemTerrain().trail[:, :2]
    offsets = [abs(trail.project(x, y)[1]) for x, y in raw]
    assert max(offsets) < 0.5
