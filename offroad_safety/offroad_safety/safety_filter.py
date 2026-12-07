"""The shared safety filter (ADR 0014), without ROS.

The command (v, w) is held for HORIZON s along its arc, and the robot's footprint is
checked every STEP s. A check hits when:

    terrain  a lethal costmap cell is under the footprint, other than the cells already
             under it now, so the robot can always move out of them;
    people   the robot's body comes within PERSON_GAP of a person in the near zone while
             the robot closes on them faster than CLOSING_SPEED.

Distances to people are measured body to body, as in the metrics (requirements, 5.2):
from the edge of the robot's footprint to the surface of the person's cylinder. The
closing speed is the robot's own: how fast that distance shrinks with the person held
where they are, so a person walking up to the robot is never a hit.

When the command hits, the linear velocity is lowered to the highest of v,
then multiples of SPEED_STEP below it, then 0, whose prediction has no hit; the angular
velocity is kept, so the robot can still turn away. If turning in place would hit too,
the robot stops. The cause is that of the command's earliest hit: people when it is a
person, or a costmap cell within CAUSE_RADIUS of any detected person (people in front
are obstacles in the costmap); otherwise terrain.
"""

import math
from dataclasses import dataclass
from enum import IntEnum
from typing import NamedTuple

import numpy as np

HORIZON = 1.0  # s
STEP = 0.1  # s
PERSON_GAP = 0.5  # m, body to body
CLOSING_SPEED = 0.05  # m/s
CAUSE_RADIUS = 1.0  # m, from a costmap cell to a person's center
SPEED_STEP = 0.1  # m/s
LETHAL = 254  # Nav2's lethal cost, as offroad_costmap writes it
HALF_LENGTH = 0.35  # m, the footprint of the costmaps
HALF_WIDTH = 0.26
PERSON_RADIUS = 0.25  # m, the people in the simulation (cylinders)
# Points across the footprint, at most this far apart: below 0.15 m / sqrt(2), so a point
# falls in every 0.15 m costmap cell the footprint covers, however it is turned.
SAMPLE_SPACING = 0.09  # m


class Cause(IntEnum):
    NONE = 0
    TERRAIN = 1
    PEOPLE = 2


@dataclass(frozen=True)
class CostGrid:
    """A Nav2 costmap: data[row, column] with row along y and column along x."""

    data: np.ndarray  # uint8, shape (size_y, size_x)
    origin_x: float  # m, the corner of cell (0, 0)
    origin_y: float
    resolution: float

    def cells(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Row, column and whether inside the map, for points (..., 2)."""
        col = np.floor((points[..., 0] - self.origin_x) / self.resolution).astype(int)
        row = np.floor((points[..., 1] - self.origin_y) / self.resolution).astype(int)
        inside = (row >= 0) & (row < self.data.shape[0]) & (col >= 0) & (col < self.data.shape[1])
        return row, col, inside

    def center(self, row, col) -> tuple[float, float]:
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)


@dataclass(frozen=True)
class Detection:
    """A detected person's center in the world frame."""

    x: float
    y: float
    near: bool  # in the near zone (ADR 0009)


class Result(NamedTuple):
    linear: float
    angular: float
    cause: Cause


def footprint_points(half_length: float = HALF_LENGTH,
                     half_width: float = HALF_WIDTH) -> np.ndarray:
    """Points across the footprint in the robot's frame, shape (n, 2), edges included."""
    nx = math.ceil(2 * half_length / SAMPLE_SPACING) + 1
    ny = math.ceil(2 * half_width / SAMPLE_SPACING) + 1
    fx, ly = np.meshgrid(np.linspace(-half_length, half_length, nx),
                         np.linspace(-half_width, half_width, ny), indexing='ij')
    return np.stack([fx.ravel(), ly.ravel()], axis=-1)


def arc(x: float, y: float, yaw: float, v: float, w: float, times: np.ndarray) -> np.ndarray:
    """Poses (x, y, yaw) after holding (v, w) for each time, shape (len(times), 3)."""
    heading = yaw + w * times
    if abs(w) < 1e-6:
        px = x + v * times * math.cos(yaw)
        py = y + v * times * math.sin(yaw)
    else:
        px = x + v / w * (np.sin(heading) - math.sin(yaw))
        py = y - v / w * (np.cos(heading) - math.cos(yaw))
    return np.stack([px, py, heading], axis=-1)


def body_gap(poses: np.ndarray, px: np.ndarray, py: np.ndarray,
             half_length: float = HALF_LENGTH, half_width: float = HALF_WIDTH,
             person_radius: float = PERSON_RADIUS) -> np.ndarray:
    """Distance from the robot's footprint at each pose (..., 3) to the surface of each
    person centered at (px, py); negative when they overlap. Shape (poses, people)."""
    poses = np.atleast_2d(poses)
    dx = np.asarray(px)[None, :] - poses[:, 0:1]
    dy = np.asarray(py)[None, :] - poses[:, 1:2]
    c, s = np.cos(poses[:, 2:3]), np.sin(poses[:, 2:3])
    forward = np.abs(c * dx + s * dy) - half_length
    left = np.abs(-s * dx + c * dy) - half_width
    outside = np.hypot(np.maximum(forward, 0.0), np.maximum(left, 0.0))
    inside = np.minimum(np.maximum(forward, left), 0.0)  # <= 0 when the center is inside
    return outside + inside - person_radius


class SafetyFilter:
    def __init__(self, horizon: float = HORIZON, step: float = STEP,
                 person_gap: float = PERSON_GAP, closing_speed: float = CLOSING_SPEED,
                 cause_radius: float = CAUSE_RADIUS, speed_step: float = SPEED_STEP,
                 half_length: float = HALF_LENGTH, half_width: float = HALF_WIDTH,
                 person_radius: float = PERSON_RADIUS):
        if not (0.0 < step <= horizon and speed_step > 0.0 and person_gap >= 0.0):
            raise ValueError('need 0 < step <= horizon, speed_step > 0, person_gap >= 0')
        self.times = np.arange(1, round(horizon / step) + 1) * step
        self.step = step
        self.person_gap = person_gap
        self.closing_speed = closing_speed
        self.cause_radius = cause_radius
        self.speed_step = speed_step
        self.size = (half_length, half_width, person_radius)
        self.points = footprint_points(half_length, half_width)

    def __call__(self, v: float, w: float, pose: tuple[float, float, float],
                 grid: CostGrid | None, people: list[Detection]) -> Result:
        """Filter the command (v, w) at the robot's pose (x, y, yaw) in the grid's frame."""
        ignored = self._cells_under(np.asarray([pose]), grid)
        ignored = set() if ignored is None else ignored[0]
        hit = self._first_hit(v, w, pose, grid, people, ignored)
        if hit is None:
            return Result(v, w, Cause.NONE)
        cause = hit
        n = math.ceil(abs(v) / self.speed_step - 1e-9)
        for k in range(n - 1, -1, -1):
            slower = math.copysign(k * self.speed_step, v)
            if self._first_hit(slower, w, pose, grid, people, ignored) is None:
                return Result(slower, w, cause)
        return Result(0.0, 0.0, cause)

    def _cells_under(self, poses: np.ndarray, grid: CostGrid | None) -> list[set] | None:
        """The lethal cells under the footprint at each pose."""
        if grid is None:
            return None
        c, s = np.cos(poses[:, 2:3]), np.sin(poses[:, 2:3])
        fx, ly = self.points[None, :, 0], self.points[None, :, 1]
        world = np.stack([poses[:, 0:1] + c * fx - s * ly,
                          poses[:, 1:2] + s * fx + c * ly], axis=-1)
        row, col, inside = grid.cells(world)
        cells = []
        for r, cl, ins in zip(row, col, inside):
            lethal = grid.data[r[ins], cl[ins]] >= LETHAL
            cells.append(set(zip(r[ins][lethal].tolist(), cl[ins][lethal].tolist())))
        return cells

    def _first_hit(self, v, w, pose, grid, people, ignored) -> Cause | None:
        """The cause of the earliest hit along the arc, or None."""
        poses = arc(*pose, v, w, self.times)
        terrain = self._cells_under(poses, grid) or [set()] * len(poses)
        near = [p for p in people if p.near]
        if near:
            px = np.asarray([p.x for p in near])
            py = np.asarray([p.y for p in near])
            gaps = body_gap(np.vstack([np.asarray(pose)[None, :], poses]), px, py, *self.size)
            closing = (gaps[:-1] - gaps[1:]) / self.step
            person_hits = ((gaps[1:] < self.person_gap) & (closing > self.closing_speed)).any(1)
        else:
            person_hits = np.zeros(len(poses), dtype=bool)
        for k in range(len(poses)):
            if person_hits[k]:
                return Cause.PEOPLE
            cells = terrain[k] - ignored
            if cells:
                return Cause.PEOPLE if self._near_person(cells, grid, people) else Cause.TERRAIN
        return None

    def _near_person(self, cells, grid: CostGrid, people: list[Detection]) -> bool:
        for row, col in cells:
            cx, cy = grid.center(row, col)
            if any(math.hypot(cx - p.x, cy - p.y) <= self.cause_radius for p in people):
                return True
        return False
