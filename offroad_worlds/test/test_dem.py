import json

import numpy as np
import pytest

from offroad_worlds.dem import DATA, DEFAULT, DemTerrain


@pytest.fixture(scope='module')
def terrain():
    return DemTerrain()


def test_size_and_grid(terrain):
    assert (terrain.length_x, terrain.length_y) == (200.0, 40.0)
    assert terrain.vertices().shape == (129, 641, 3)   # 0.3125 m spacing


def test_origin_is_at_height_zero(terrain):
    assert terrain.height(np.array(0.0), np.array(0.0)) == pytest.approx(0.0, abs=1e-6)


def test_heights_match_the_stored_grid_at_grid_points(terrain):
    stored = np.load(DATA / DEFAULT / 'heights.npy')
    # Grid point (row 0, column 0) is at (-100, +20); (row 40, column 200) at (+100, -20).
    assert terrain.height(np.array(-100.0), np.array(20.0)) == pytest.approx(stored[0, 0], abs=1e-4)
    assert terrain.height(np.array(100.0), np.array(-20.0)) == pytest.approx(stored[40, 200], abs=1e-4)
    assert terrain.height(np.array(3.0), np.array(-7.0)) == pytest.approx(stored[27, 103], abs=1e-4)


def test_interpolation_is_continuous(terrain):
    x = np.linspace(-99.5, 99.5, 4001)
    z = terrain.height(x, np.full_like(x, 1.3))
    step = np.abs(np.diff(z)).max()
    assert step < 0.1   # 5 cm samples on terrain steeper than 60 degrees would exceed this


def test_trail_lies_inside_and_on_the_surface(terrain):
    trail = terrain.trail
    assert len(trail) > 150
    assert np.abs(trail[:, 0]).max() <= 100 and np.abs(trail[:, 1]).max() <= 18
    assert np.allclose(terrain.height(trail[:, 0], trail[:, 1]), trail[:, 2], atol=0.01)


def test_sources_and_licenses_are_recorded():
    meta = json.loads((DATA / DEFAULT / 'meta.json').read_text())
    assert meta['dem']['license'] == 'public domain'
    assert 'ODbL' in meta['trail']['license']
    assert (DATA / DEFAULT / 'README.md').exists()


def test_slopes_are_those_of_real_forest_terrain(terrain):
    """Strip C crosses a steep sidehill: median slope about 18 degrees (ADR 0004)."""
    z = np.load(DATA / DEFAULT / 'heights.npy').astype(float)
    gy, gx = np.gradient(z, 1.0)
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    assert 15 < np.median(slope) < 21
