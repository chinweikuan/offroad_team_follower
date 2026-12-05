"""Geometric people detector (ADR 0009), without ROS.

Instead of rendering sensors and running a detector on their data, it decides from the
true positions which people a sensor could see, and reports where they are relative to
the robot. A person is detected when they are in one of two zones:

    near   within near_range (3 m) of the sensor, in any direction (lidar clustering)
    far    from near_range to far_range (20 m), within far_fov (120 degrees) ahead
           (the front camera with a person detector)

and at least one of three points on them (feet, waist, head) has a clear line of sight
from the sensor: not below the terrain anywhere along the line, and not through a person
standing in between. Distances and the field of view are measured horizontally.

The terrain is the true one, any object with height(x, y), such as offroad_worlds'
DemTerrain: occlusion is physical, so it follows the real ground, not the robot's map.

Noise is off by default, which makes the detector ideal. Its parameters are for the
robustness experiments; delay is handled by the ROS node.
"""

import math
from dataclasses import dataclass

import numpy as np

NEAR, FAR = 1, 2  # the zones, as in offroad_msgs/PersonDetection


@dataclass(frozen=True)
class DetectorParams:
    near_range: float = 3.0  # m
    far_range: float = 20.0  # m
    far_fov: float = math.radians(120.0)  # rad, full angle
    person_radius: float = 0.25  # m, as the people in the simulation (cylinders)
    person_height: float = 1.7  # m
    sight_heights: tuple = (0.2, 0.9, 1.6)  # m above the ground: feet, waist, head
    terrain_step: float = 0.2  # m between terrain samples along a line of sight
    # Noise, all 0 by default.
    far_range_error: float = 0.0  # standard deviation, as a fraction of the range
    far_bearing_error: float = 0.0  # standard deviation, rad
    near_position_error: float = 0.0  # standard deviation per axis, m
    miss_rate: float = 0.0  # probability that a visible person is not reported


def validate(params: DetectorParams) -> None:
    """Raise ValueError if the parameters make no sense."""
    if not 0.0 < params.near_range < params.far_range:
        raise ValueError('need 0 < near_range < far_range')
    if not 0.0 < params.far_fov <= 2.0 * math.pi:
        raise ValueError('far_fov must be in (0, 2 pi]')
    if params.person_radius <= 0.0 or params.person_height <= 0.0:
        raise ValueError('person_radius and person_height must be positive')
    if not params.sight_heights or not all(
            0.0 <= h <= params.person_height for h in params.sight_heights):
        raise ValueError('sight_heights must be within the person')
    if params.terrain_step <= 0.0:
        raise ValueError('terrain_step must be positive')
    if min(params.far_range_error, params.far_bearing_error, params.near_position_error) < 0:
        raise ValueError('noise standard deviations must not be negative')
    if not 0.0 <= params.miss_rate <= 1.0:
        raise ValueError('miss_rate must be in [0, 1]')


@dataclass(frozen=True)
class Person:
    id: int
    x: float  # m, world frame
    y: float
    z: float  # the ground under the person


@dataclass(frozen=True)
class Detection:
    id: int
    zone: int  # NEAR or FAR
    x: float  # m, relative to the robot: forward along its heading
    y: float  # m, to its left


@dataclass(frozen=True)
class Pose:
    """Where the robot and its sensor are, in the world frame."""

    x: float  # the robot (base_footprint)
    y: float
    yaw: float  # rad, the robot's heading
    sensor_x: float  # the sensor's origin
    sensor_y: float
    sensor_z: float


class Detector:
    def __init__(self, terrain, params: DetectorParams = DetectorParams(),
                 rng: np.random.Generator | None = None):
        validate(params)
        self.terrain = terrain
        self.params = params
        self.rng = rng if rng is not None else np.random.default_rng()

    def detect(self, pose: Pose, people: list[Person]) -> list[Detection]:
        detections = []
        for person in people:
            zone = self.zone(pose, person)
            if zone is None or not self.visible(pose, person, people):
                continue
            if self.params.miss_rate > 0.0 and self.rng.random() < self.params.miss_rate:
                continue
            detections.append(self.measure(pose, person, zone))
        return detections

    def zone(self, pose: Pose, person: Person) -> int | None:
        """NEAR or FAR if the person is within a zone of the sensor, else None."""
        dx, dy = person.x - pose.sensor_x, person.y - pose.sensor_y
        distance = math.hypot(dx, dy)
        if distance <= self.params.near_range:
            return NEAR
        if distance > self.params.far_range:
            return None
        bearing = wrap(math.atan2(dy, dx) - pose.yaw)
        return FAR if abs(bearing) <= self.params.far_fov / 2 else None

    def visible(self, pose: Pose, person: Person, people: list[Person]) -> bool:
        """True if any sight point on the person has a clear line from the sensor."""
        sensor = np.array([pose.sensor_x, pose.sensor_y, pose.sensor_z])
        others = [p for p in people if p.id != person.id]
        for height in self.params.sight_heights:
            target = np.array([person.x, person.y, person.z + height])
            if not self.terrain_blocks(sensor, target) and not any(
                    self.person_blocks(sensor, target, other) for other in others):
                return True
        return False

    def terrain_blocks(self, sensor: np.ndarray, target: np.ndarray) -> bool:
        """True if the ground rises above the line anywhere between its ends.

        Samples start one step from the sensor and stop at the person's surface, so
        the ground right under either end, which the line meets at a shallow angle,
        does not count.
        """
        horizontal = math.hypot(*(target[:2] - sensor[:2]))
        stop = horizontal - self.params.person_radius
        if stop <= self.params.terrain_step:
            return False
        s = np.arange(self.params.terrain_step, stop, self.params.terrain_step)
        t = s / horizontal
        points = sensor + np.outer(t, target - sensor)
        ground = self.terrain.height(points[:, 0], points[:, 1])
        return bool(np.any(ground > points[:, 2]))

    def person_blocks(self, sensor: np.ndarray, target: np.ndarray, other: Person) -> bool:
        """True if the line passes through the other person's cylinder before the target."""
        d = target[:2] - sensor[:2]
        length2 = float(d @ d)
        if length2 == 0.0:
            return False
        center = np.array([other.x, other.y])
        t = float((center - sensor[:2]) @ d) / length2
        if not 0.0 < t < 1.0:
            return False  # behind the sensor or beyond the target
        closest = sensor + t * (target - sensor)
        if math.hypot(*(closest[:2] - center)) > self.params.person_radius:
            return False
        return other.z <= closest[2] <= other.z + self.params.person_height

    def measure(self, pose: Pose, person: Person, zone: int) -> Detection:
        """The person's position relative to the robot, with noise if it is set."""
        dx, dy = person.x - pose.x, person.y - pose.y
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        x, y = c * dx + s * dy, -s * dx + c * dy
        p = self.params
        if zone == NEAR and p.near_position_error > 0.0:
            x += self.rng.normal(0.0, p.near_position_error)
            y += self.rng.normal(0.0, p.near_position_error)
        elif zone == FAR and (p.far_range_error > 0.0 or p.far_bearing_error > 0.0):
            distance, bearing = math.hypot(x, y), math.atan2(y, x)
            distance *= 1.0 + self.rng.normal(0.0, p.far_range_error)
            bearing += self.rng.normal(0.0, p.far_bearing_error)
            x, y = distance * math.cos(bearing), distance * math.sin(bearing)
        return Detection(person.id, zone, x, y)


def wrap(angle: float) -> float:
    """The angle in [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi
