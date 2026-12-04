"""Real terrain: heights from a digital elevation model (DEM), cut along a trail.

tools/terrain_extract/extract_strip.py writes each terrain to data/<name>/:
    heights.npy  heights on a 1 m grid in the strip's frame (row 0 at +y, column 0 at
                 -x), relative to the origin, which lies on the trail
    trail.csv    the trail line in the same frame (x, y, z), every 1 m
    meta.json    size, georeference and sources (see data/<name>/README.md)

Between grid points the height is interpolated bilinearly, so any mesh spacing samples
the same surface. The DEM has 1 m cells, so a finer mesh adds no real detail.
"""

import json
from pathlib import Path

import numpy as np

from offroad_worlds.terrain import grid_vertices

DATA = Path(__file__).resolve().parent / 'data'
DEFAULT = 'weasel_trail_c'


class DemTerrain:
    def __init__(self, name: str = DEFAULT, cell: float = 0.3125):
        folder = DATA / name
        self.name = name
        self.meta = json.loads((folder / 'meta.json').read_text())
        self.length_x = float(self.meta['length_x'])
        self.length_y = float(self.meta['length_y'])
        self.cell = cell
        self._step = float(self.meta['cell'])
        self._z = np.load(folder / 'heights.npy').astype(np.float64)
        expected = (round(self.length_y / self._step) + 1, round(self.length_x / self._step) + 1)
        if self._z.shape != expected:
            raise ValueError(f'{name}: heights.npy is {self._z.shape}, expected {expected}')
        self.trail = np.loadtxt(folder / 'trail.csv', delimiter=',', skiprows=1)

    @property
    def description(self) -> str:
        return f'DEM {self.name}, cell {self.cell} m'

    def height(self, x, y) -> np.ndarray:
        """Height at (x, y), in meters, relative to the origin. Clamped at the edges."""
        x = np.asarray(x, dtype=np.float64)
        y = np.asarray(y, dtype=np.float64)
        rows, cols = self._z.shape
        col = np.clip((x + self.length_x / 2) / self._step, 0, cols - 1)
        row = np.clip((self.length_y / 2 - y) / self._step, 0, rows - 1)
        c0 = np.minimum(np.floor(col).astype(int), cols - 2)
        r0 = np.minimum(np.floor(row).astype(int), rows - 2)
        fc, fr = col - c0, row - r0
        z = self._z
        return (z[r0, c0] * (1 - fc) * (1 - fr) + z[r0, c0 + 1] * fc * (1 - fr)
                + z[r0 + 1, c0] * (1 - fc) * fr + z[r0 + 1, c0 + 1] * fc * fr)

    def vertices(self) -> np.ndarray:
        """Mesh vertices, shape (rows, columns, 3); see grid_vertices()."""
        return grid_vertices(self.height, self.length_x, self.length_y, self.cell)
