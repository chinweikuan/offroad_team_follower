"""The route handed to the controller (ADR 0018): the path from the robot to the plan's
target, shifted by its offset, as poses every STEP m.

The route starts at the robot's own place beside the path and blends to the plan's
offset over BLEND m, so the controller is never asked to jump sideways: back onto the
path after drifting off it, or out to the side to yield. Every pose faces along the path
in its direction of travel, also when the target is behind the robot: the robot then
backs up, still facing forward. A plan to stand still, or a target closer than STEP,
gives no route (`stands`).

`target` is the plan's target in the path's frame: with the speed limit and whether it
stands, the decision the student learns (ADR 0023).
"""

import numpy as np

from offroad_follower.path import Path
from offroad_follower.plan import Plan

STEP = 0.1  # m between poses
BLEND = 2.0  # m along the path to reach the plan's offset


def stands(plan: Plan, robot_s: float) -> bool:
    """Whether the plan gives no route: a speed limit of 0, or a target within STEP."""
    return plan.speed <= 0.0 or abs(plan.target_s - robot_s) < STEP


def target(path: Path, plan: Plan) -> np.ndarray:
    """(x, y) of the plan's target: the path at target_s, offset to its left."""
    return np.asarray(path.point(plan.target_s, plan.offset), dtype=float)


def route(path: Path, plan: Plan, robot_s: float, robot_d: float) -> np.ndarray:
    """(n, 3) poses x, y, yaw; empty when the robot is to stand still."""
    length = plan.target_s - robot_s
    if stands(plan, robot_s):
        return np.empty((0, 3))
    n = int(np.ceil(abs(length) / STEP)) + 1
    s = np.linspace(robot_s, plan.target_s, n)
    blend = np.clip(np.abs(s - robot_s) / BLEND, 0.0, 1.0)
    d = robot_d + (plan.offset - robot_d) * blend
    xy = path.point(s, d)
    return np.column_stack([xy, path.heading(s)])
