import numpy as np
import pytest

from offroad_worlds.terrain import Terrain, TerrainSpec

SMALL = TerrainSpec(length_x=20.0, length_y=10.0, cell=0.5)


def test_same_seed_same_terrain():
    assert np.array_equal(Terrain(SMALL).vertices(), Terrain(SMALL).vertices())


def test_different_seed_different_terrain():
    other = TerrainSpec(length_x=20.0, length_y=10.0, cell=0.5, seed=1)
    assert not np.allclose(Terrain(SMALL).vertices(), Terrain(other).vertices())


def test_spawn_point_is_at_height_zero():
    assert Terrain(TerrainSpec()).height(np.array(0.0), np.array(0.0)) == pytest.approx(0.0, abs=1e-9)


def test_resolution_only_changes_sampling():
    """A coarse grid's vertices are a subset of a fine grid's, with the same heights."""
    coarse = Terrain(SMALL).vertices()
    fine = Terrain(TerrainSpec(length_x=20.0, length_y=10.0, cell=0.25)).vertices()
    assert np.allclose(coarse, fine[::2, ::2], atol=1e-5)


def test_grid_layout():
    vertices = Terrain(SMALL).vertices()
    assert vertices.shape == (21, 41, 3)
    assert vertices[0, 0, :2] == pytest.approx([-10.0, 5.0])   # row 0 at +y, column 0 at -x
    assert vertices[-1, -1, :2] == pytest.approx([10.0, -5.0])


def test_height_spread_matches_spec():
    z = Terrain(TerrainSpec()).vertices()[..., 2]
    assert 0.4 < z.std() < 0.8   # height_std 0.6, estimated from one finite map


def test_size_must_be_a_multiple_of_cell():
    with pytest.raises(ValueError):
        TerrainSpec(length_x=20.0, length_y=10.0, cell=0.3).grid_shape()
