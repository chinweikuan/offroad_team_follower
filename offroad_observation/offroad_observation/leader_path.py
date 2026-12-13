"""The leader's path in the student's observation (ADR 0022), without ROS.

The baseline follows the leader's breadcrumbs (ADR 0018): the leader's positions from the
beacon, placed with the robot's own motion. The student must have the same, whatever
method drives, so the observation builds them itself, with the baseline's own code
(offroad_follower's Breadcrumbs and first_path) and its inputs: the robot's pose, the
beacon's leader and the members detected. Like the baseline, it starts when the episode
does, and keeps the path from KEEP_BEHIND m behind the robot to its far end.
"""

import math

import numpy as np
from offroad_follower.baseline import first_path
from offroad_follower.path import Breadcrumbs


class LeaderPath:
    def __init__(self):
        self.path: Breadcrumbs | None = None

    def reset(self) -> None:
        """A new episode: the path starts again at the next update."""
        self.path = None

    def update(self, robot, leader_xy, detections) -> np.ndarray:
        """robot: (x, y, yaw); leader_xy and detections (id -> (x, y)) in the same frame,
        the leader not among the detections. Returns the path's points relative to the
        robot, (n, 2), x forward and y left, from behind it to the far end."""
        if self.path is None:
            self.path = Breadcrumbs(*first_path(robot, leader_xy, detections))
        else:
            self.path.add(*leader_xy)
        self.path.cut(self.path.project(robot[0], robot[1])[0])
        return relative(self.path.xy, robot)


def relative(xy: np.ndarray, robot) -> np.ndarray:
    """Points (n, 2) in the robot's frame."""
    x, y, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    d = np.asarray(xy, dtype=float) - (x, y)
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], axis=-1)
