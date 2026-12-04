"""Split the terrain's visual mesh into square tiles.

Why: Gazebo renders every sensor by drawing the scene, and it can skip a mesh only when
the whole mesh is outside a sensor's view (frustum culling). One mesh for the whole map
is always partly in view, so all of it is drawn for every sensor, every frame. Tiles
outside the view are skipped. In phase 0.3, 80 tiles of 10 x 10 m made the all-sensor
world 3x faster (docs/verification/large_map_rtf.md). Collision keeps one mesh: physics
does not draw anything.
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class Tile:
    row: int               # tile index along the grid rows (0 at the +y edge)
    col: int               # tile index along the grid columns (0 at the -x edge)
    vertices: np.ndarray   # shape (h, w, 3): a block of the full vertex grid


def split_into_tiles(vertices: np.ndarray, cells: int) -> list[Tile]:
    """Split a vertex grid into tiles of `cells` x `cells` grid cells.

    vertices: shape (rows, columns, 3), as from Terrain.vertices(). A grid with
        r x c vertices has (r - 1) x (c - 1) cells.
    cells: grid cells per tile side, at least 1.

    Requirements (test/test_tiling.py checks each one):
    - Each tile is a contiguous block of `vertices`, copied unchanged.
    - Neighboring tiles share their edge vertices, so the tiles join without gaps.
    - Every grid cell belongs to exactly one tile; no triangle is lost or duplicated.
    - Tiles are `cells` cells wide, except the last row and column of tiles, which are
      smaller when the grid does not divide evenly.
    - Tiles are returned row by row: (0, 0), (0, 1), ..., (1, 0), ...
    - cells < 1 raises ValueError.
    """
    if cells < 1:
        raise ValueError(f'cells must be at least 1, got {cells}')

    rows, cols, _ = vertices.shape
    tiles = []
    tile_row = 0
    tile_col = 0
    for row_0 in range(0, rows - 1, cells):
        for col_0 in range(0, cols - 1, cells):
            tile_vertices = vertices[row_0:row_0 + cells + 1, col_0:col_0 + cells + 1].copy()
            tiles.append(Tile(row=tile_row, col=tile_col, vertices=tile_vertices))
            tile_col += 1
        tile_row += 1
        tile_col = 0
    return tiles
