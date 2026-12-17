"""The student's output (ADR 0023): the rule program's decision, relative to the robot and
on the leader's breadcrumb path the robot sees. Plain numpy and offroad_follower's path.

    ahead   m along the breadcrumbs from the robot to the target; negative backs up
    offset  m to the left of the breadcrumbs at the target
    speed   m/s, the speed limit
    stand   no route: the decision stands still (offroad_follower.route.stands)

The teacher decides on the true trail, the student on the breadcrumbs, which can lie
0.5 m to its side and more where the leader yielded. A label keeps the teacher's target
where it is in the world: put in the robot's frame and projected onto the breadcrumbs of
the same row (`labels`). The student node turns the numbers back into a target on the
same path (`target_on`) and a route with offroad_follower.route, as the baseline does.
"""

import math

import numpy as np
from offroad_follower.path import Breadcrumbs

OUTPUTS = ('ahead', 'offset', 'speed')


def path_of(points: np.ndarray) -> Breadcrumbs | None:
    """The breadcrumbs from the observation's path points (n, 2) in the robot's frame,
    NaN-padded; None with fewer than two."""
    points = np.asarray(points, dtype=float)
    points = points[np.isfinite(points).all(axis=1)]
    return Breadcrumbs.from_points(points) if len(points) >= 2 else None


def in_robot_frame(xy, pose) -> np.ndarray:
    """(x, y) in odom to the frame of the robot at pose (x, y, yaw): x forward, y left."""
    dx, dy = xy[0] - pose[0], xy[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy])


def labels(path: Breadcrumbs, target_xy) -> tuple[float, float]:
    """(ahead, offset) of a target in the robot's frame, on path."""
    robot_s, _ = path.project(0.0, 0.0)
    target_s, offset = path.project(float(target_xy[0]), float(target_xy[1]))
    return target_s - robot_s, offset


def target_on(path: Breadcrumbs, ahead: float) -> tuple[float, float, float]:
    """(target_s, robot_s, robot_d) on path for a decision `ahead` of the robot."""
    robot_s, robot_d = path.project(0.0, 0.0)
    return robot_s + ahead, robot_s, robot_d
