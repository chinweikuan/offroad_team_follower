"""Synthetic terrain: height as a continuous function of (x, y).

The height is a sum of cosine waves with random directions, wavelengths and phases,
drawn from a seed. Because it is a function and not a grid, the same seed gives the same
terrain at any mesh resolution: a finer mesh samples the same surface more densely. That
makes mesh resolutions comparable.

The wavelengths follow a Gaussian spectrum, so features narrower than about
`feature_length` are rare. With the defaults the terrain has smooth hills and hollows
a few meters across, like the synthetic map of phase 0.3.

The default world uses real terrain instead (dem.py, ADR 0004). The synthetic terrain
remains for tests and for experiments that need many different maps.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class TerrainSpec:
    length_x: float = 200.0       # m, along the trail
    length_y: float = 40.0        # m, across the trail
    cell: float = 0.3125          # m, mesh grid spacing (see ADR 0002)
    feature_length: float = 8.0   # m, typical width of hills and hollows
    height_std: float = 0.6       # m, standard deviation of the height
    waves: int = 256
    seed: int = 0

    def grid_shape(self) -> tuple[int, int]:
        """(rows, columns) of mesh vertices. Rows run along y, columns along x."""
        nx = self.length_x / self.cell
        ny = self.length_y / self.cell
        if not (nx.is_integer() and ny.is_integer()):
            raise ValueError('length_x and length_y must be multiples of cell')
        return int(ny) + 1, int(nx) + 1


def grid_vertices(height, length_x: float, length_y: float, cell: float) -> np.ndarray:
    """Sample height(x, y) on the mesh grid centered on the origin.

    Returns shape (rows, columns, 3). Row 0 is at +y, column 0 at -x, matching an image
    of the map seen from above.
    """
    rows, cols = TerrainSpec(length_x=length_x, length_y=length_y, cell=cell).grid_shape()
    xs = np.linspace(-length_x / 2, length_x / 2, cols)
    ys = np.linspace(length_y / 2, -length_y / 2, rows)
    gx, gy = np.meshgrid(xs, ys)
    return np.stack([gx, gy, height(gx, gy)], axis=-1).astype(np.float32)


class Terrain:
    def __init__(self, spec: TerrainSpec):
        self.spec = spec
        rng = np.random.default_rng(spec.seed)
        # Spectrum amplitude exp(-(k * feature_length)^2), k in cycles per meter: wave
        # vectors are Gaussian with this standard deviation per axis.
        sigma = 1.0 / (2.0 * spec.feature_length)
        self._k = rng.normal(0.0, sigma, size=(spec.waves, 2)) * 2.0 * np.pi  # rad/m
        self._phase = rng.uniform(0.0, 2.0 * np.pi, size=spec.waves)
        # A sum of n cosines with random phases has variance n / 2.
        self._amplitude = spec.height_std * np.sqrt(2.0 / spec.waves)
        self._offset = 0.0
        self._offset = float(self.height(np.array(0.0), np.array(0.0)))  # z(0, 0) = 0

    @property
    def cell(self) -> float:
        return self.spec.cell

    @property
    def description(self) -> str:
        return f'synthetic, seed {self.spec.seed}, cell {self.spec.cell} m'

    def height(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Height at (x, y), in meters. The spawn point (0, 0) is at height 0."""
        x = np.asarray(x, dtype=np.float64)
        y = np.asarray(y, dtype=np.float64)
        flat_x, flat_y = x.ravel(), y.ravel()
        z = np.empty(flat_x.shape)
        for start in range(0, len(flat_x), 65536):  # bounded memory
            sx, sy = flat_x[start:start + 65536], flat_y[start:start + 65536]
            angle = np.outer(sx, self._k[:, 0]) + np.outer(sy, self._k[:, 1]) + self._phase
            z[start:start + 65536] = np.cos(angle).sum(axis=1)
        return (z * self._amplitude - self._offset).reshape(x.shape)

    def vertices(self) -> np.ndarray:
        """Mesh vertices, shape (rows, columns, 3); see grid_vertices()."""
        return grid_vertices(self.height, self.spec.length_x, self.spec.length_y, self.spec.cell)
