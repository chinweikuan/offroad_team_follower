"""The requirements for split_into_tiles (offroad_worlds/tiling.py).

Two grids: one that divides evenly into tiles, and one that does not, so the last row
and column of tiles are smaller.
"""

import numpy as np
import pytest

from offroad_worlds.tiling import split_into_tiles


def make_grid(rows, cols):
    """A vertex grid whose every vertex is unique, so a misplaced vertex is visible."""
    r, c = np.meshgrid(np.arange(rows), np.arange(cols), indexing='ij')
    return np.stack([c, -r, r * 1000 + c], axis=-1).astype(np.float32)


# (vertex rows, vertex columns, cells per tile, expected tile rows, expected tile columns)
CASES = [
    pytest.param(9, 17, 4, 2, 4, id='divides evenly'),
    pytest.param(8, 12, 3, 3, 4, id='remainder at the edges'),
    pytest.param(5, 5, 10, 1, 1, id='one tile larger than the grid'),
]


@pytest.mark.parametrize('rows, cols, cells, tile_rows, tile_cols', CASES)
def test_tile_count_and_order(rows, cols, cells, tile_rows, tile_cols):
    tiles = split_into_tiles(make_grid(rows, cols), cells)
    assert [(t.row, t.col) for t in tiles] == [
        (r, c) for r in range(tile_rows) for c in range(tile_cols)]


@pytest.mark.parametrize('rows, cols, cells, tile_rows, tile_cols', CASES)
def test_each_tile_is_an_unchanged_block_of_the_grid(rows, cols, cells, tile_rows, tile_cols):
    grid = make_grid(rows, cols)
    for tile in split_into_tiles(grid, cells):
        r0, c0 = tile.row * cells, tile.col * cells
        h, w = tile.vertices.shape[:2]
        assert np.array_equal(tile.vertices, grid[r0:r0 + h, c0:c0 + w])


@pytest.mark.parametrize('rows, cols, cells, tile_rows, tile_cols', CASES)
def test_tile_size(rows, cols, cells, tile_rows, tile_cols):
    for tile in split_into_tiles(make_grid(rows, cols), cells):
        h, w = tile.vertices.shape[:2]
        # cells + 1 vertices per side, fewer only in the last row or column of tiles.
        assert h == (cells + 1 if tile.row < tile_rows - 1 else rows - tile.row * cells)
        assert w == (cells + 1 if tile.col < tile_cols - 1 else cols - tile.col * cells)
        assert h >= 2 and w >= 2


@pytest.mark.parametrize('rows, cols, cells, tile_rows, tile_cols', CASES)
def test_neighbors_share_edge_vertices(rows, cols, cells, tile_rows, tile_cols):
    tiles = {(t.row, t.col): t.vertices for t in split_into_tiles(make_grid(rows, cols), cells)}
    for (r, c), vertices in tiles.items():
        if (r, c + 1) in tiles:
            assert np.array_equal(vertices[:, -1], tiles[(r, c + 1)][:, 0])
        if (r + 1, c) in tiles:
            assert np.array_equal(vertices[-1], tiles[(r + 1, c)][0])


@pytest.mark.parametrize('rows, cols, cells, tile_rows, tile_cols', CASES)
def test_every_cell_in_exactly_one_tile(rows, cols, cells, tile_rows, tile_cols):
    grid = make_grid(rows, cols)
    count = np.zeros((rows - 1, cols - 1), dtype=int)
    for tile in split_into_tiles(grid, cells):
        h, w = tile.vertices.shape[:2]
        r0, c0 = tile.row * cells, tile.col * cells
        count[r0:r0 + h - 1, c0:c0 + w - 1] += 1
    assert (count == 1).all()


@pytest.mark.parametrize('cells', [0, -1])
def test_cells_must_be_positive(cells):
    with pytest.raises(ValueError):
        split_into_tiles(make_grid(5, 5), cells)
