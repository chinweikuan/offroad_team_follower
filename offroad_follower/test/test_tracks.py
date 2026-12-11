"""Velocities from positions."""

import numpy as np
import pytest

from offroad_follower.tracks import WINDOW, Tracks


def test_velocity_over_the_window():
    tracks = Tracks()
    for k in range(20):
        t = k * 0.1
        tracks.update(t, {1: (0.6 * t, 0.0), 2: (0.0, -0.3 * t)})
    assert tracks.velocity(1) == pytest.approx([0.6, 0.0])
    assert tracks.velocity(2) == pytest.approx([0.0, -0.3])
    assert tracks._history[1][0][0] == pytest.approx(1.9 - WINDOW)  # WINDOW s kept


def test_zero_at_first_and_forgotten_out_of_sight():
    tracks = Tracks()
    tracks.update(0.0, {1: (0.0, 0.0)})
    assert np.all(tracks.velocity(1) == 0.0)
    tracks.update(0.1, {1: (0.1, 0.0)})
    assert tracks.velocity(1) == pytest.approx([1.0, 0.0])
    tracks.update(0.2, {})
    assert np.all(tracks.velocity(1) == 0.0)
