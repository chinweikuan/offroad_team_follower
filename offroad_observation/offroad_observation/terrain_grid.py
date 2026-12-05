"""The terrain part of the observation (ADR 0010), without ROS.

A grid of SIZE x SIZE cells of RESOLUTION m around the robot, rotated with it. Each cell
is sampled at SAMPLES x SAMPLES points and gets:

    cost   the highest terrain cost among its points (Nav2 values, no inflation)
    seen   the fraction of its points whose ground the terrain map has seen

The samples are 0.094 m apart. A square lattice of spacing d, rotated any way, puts a
point inside every square of side d * sqrt(2) or more, so every 0.15 m costmap cell is
sampled and a narrow ledge cannot slip between samples. Points outside the maps count as
cost 0 and not seen. Cell (i, j) has its center at
x = (i + 0.5 - SIZE / 2) * RESOLUTION forward and y = (j + 0.5 - SIZE / 2) * RESOLUTION
to the left of the robot, as in offroad_msgs/Observation.
"""

import math
from dataclasses import dataclass

import numpy as np

SIZE = 16
RESOLUTION = 0.75  # m
SAMPLES = 8  # per side of a cell: 0.094 m apart, below 0.15 m / sqrt(2)


def sample_points(x: float, y: float, yaw: float, size: int = SIZE,
                  resolution: float = RESOLUTION, samples: int = SAMPLES) -> np.ndarray:
    """World coordinates of the sample points, shape (size, size, samples * samples, 2)."""
    cell = (np.arange(size) + 0.5 - size / 2) * resolution
    offset = (np.arange(samples) + 0.5 - samples / 2) * (resolution / samples)
    forward = (cell[:, None] + offset[None, :]).reshape(-1)  # size * samples values
    fx, ly = np.meshgrid(forward, forward, indexing='ij')  # robot frame: forward, left
    c, s = math.cos(yaw), math.sin(yaw)
    wx = x + c * fx - s * ly
    wy = y + s * fx + c * ly
    # (size * samples, size * samples) -> (size, samples, size, samples) -> cells
    points = np.stack([wx, wy], axis=-1).reshape(size, samples, size, samples, 2)
    return points.transpose(0, 2, 1, 3, 4).reshape(size, size, samples * samples, 2)


@dataclass(frozen=True)
class Costmap:
    """A Nav2 costmap: data[row, column] with row along y and column along x."""

    data: np.ndarray  # uint8, shape (size_y, size_x)
    origin_x: float  # m, the corner of cell (0, 0)
    origin_y: float
    resolution: float

    def sample(self, points: np.ndarray) -> np.ndarray:
        """Cost at each point; 0 outside the map."""
        col = np.floor((points[..., 0] - self.origin_x) / self.resolution).astype(int)
        row = np.floor((points[..., 1] - self.origin_y) / self.resolution).astype(int)
        inside = (row >= 0) & (row < self.data.shape[0]) & (col >= 0) & (col < self.data.shape[1])
        cost = np.zeros(points.shape[:-1], dtype=np.uint8)
        cost[inside] = self.data[row[inside], col[inside]]
        return cost


@dataclass(frozen=True)
class ObservedMask:
    """Which cells of a grid map have a seen elevation.

    grid_map's layout: row r runs along -x and column c along -y from the corner at
    (center_x + length_x / 2, center_y + length_y / 2), with the default start index.
    """

    observed: np.ndarray  # bool, shape (rows, columns)
    center_x: float
    center_y: float
    resolution: float

    def sample(self, points: np.ndarray) -> np.ndarray:
        """True where the point's cell was seen; False outside the map."""
        rows, cols = self.observed.shape
        top_x = self.center_x + rows * self.resolution / 2
        top_y = self.center_y + cols * self.resolution / 2
        row = np.floor((top_x - points[..., 0]) / self.resolution).astype(int)
        col = np.floor((top_y - points[..., 1]) / self.resolution).astype(int)
        inside = (row >= 0) & (row < rows) & (col >= 0) & (col < cols)
        seen = np.zeros(points.shape[:-1], dtype=bool)
        seen[inside] = self.observed[row[inside], col[inside]]
        return seen


def terrain_channels(costmap: Costmap, observed: ObservedMask, x: float, y: float,
                     yaw: float) -> tuple[np.ndarray, np.ndarray]:
    """(cost, seen), each of shape (SIZE, SIZE), for the robot at (x, y) facing yaw."""
    points = sample_points(x, y, yaw)
    cost = costmap.sample(points).max(axis=-1).astype(np.uint8)
    seen = observed.sample(points).mean(axis=-1).astype(np.float32)
    return cost, seen
