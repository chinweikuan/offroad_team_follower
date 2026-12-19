"""The student's output (ADR 0025): its route as POINTS points in the robot's frame, evenly
spaced along it from the robot to its end, and the speed limit. Plain numpy.

    points_of(route)    a route (n, 2) from the robot -> (POINTS, 2)
    route_from(points)  (POINTS, 2) -> the route (m, 2) from the robot, every SPACING m
    recorded(xy, length)  a route as the recorder keeps it -> the route, to its length

The route starts at the robot, so the first of POINTS + 1 evenly spaced points is the
robot itself and is not output. Its length is the points'. Joining the points with
straight lines gives the route the interface check executed through 16 points: the
teacher's route kept its lead through them (ADR 0025).

Standing still is a route shorter than MIN_ROUTE or a speed limit of 0, as
offroad_follower's `route` defines it; the label then has no points.
"""

import math

import numpy as np

POINTS = 15
OUTPUTS = tuple(f'{axis}{i}' for i in range(1, POINTS + 1) for axis in 'xy') + ('speed',)
ROUTE = slice(0, 2 * POINTS)    # the outputs that are the route's coordinates
SPEED = 2 * POINTS              # the output that is the speed limit
SPACING = 0.05                  # m between the poses of the route handed to the controller
MIN_ROUTE = 0.1                 # m, offroad_follower.route.STEP: shorter stands still


def in_robot_frame(xy, pose) -> np.ndarray:
    """Points (n, 2), or one (2,), in odom to the frame of the robot at pose (x, y, yaw):
    x forward, y left."""
    xy = np.asarray(xy, dtype=float)
    dx, dy = xy[..., 0] - pose[0], xy[..., 1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.stack([c * dx + s * dy, -s * dx + c * dy], axis=-1)


def to_odom(xy, pose) -> np.ndarray:
    """Points (n, 2) in the frame of the robot at pose (x, y, yaw) to odom."""
    xy = np.asarray(xy, dtype=float)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.stack([pose[0] + c * xy[..., 0] - s * xy[..., 1],
                     pose[1] + s * xy[..., 0] + c * xy[..., 1]], axis=-1)


def arc(xy: np.ndarray) -> np.ndarray:
    """The distance along a polyline (n, 2) at each of its points."""
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])


def along(xy: np.ndarray, at: np.ndarray) -> np.ndarray:
    """The points of the polyline xy (n >= 2, 2) at the distances `at` along it."""
    s = arc(xy)
    return np.column_stack([np.interp(at, s, xy[:, 0]), np.interp(at, s, xy[:, 1])])


def recorded(xy, length: float) -> np.ndarray | None:
    """The route from the recorder's points (n, 2), every 0.25 m from its start and NaN
    after its end, and its length: the last stretch, under 0.25 m, extended from the last
    point along the last segment to the length. None with fewer than two points: a route
    under 0.25 m, whose direction is not kept."""
    xy = np.asarray(xy, dtype=float)
    xy = xy[np.isfinite(xy).all(axis=1)]
    if len(xy) < 2:
        return None
    s = arc(xy)
    rest = float(length) - s[-1]
    if rest > 1e-6:
        step = xy[-1] - xy[-2]
        norm = float(np.linalg.norm(step))
        if norm > 0.0:
            xy = np.vstack([xy, xy[-1] + step / norm * rest])
    return xy


def points_of(route) -> np.ndarray:
    """(POINTS, 2): the route (n >= 2, 2), starting at the robot, at POINTS + 1 evenly
    spaced distances from its start to its end, the start left out."""
    route = np.asarray(route, dtype=float)
    return along(route, np.linspace(0.0, arc(route)[-1], POINTS + 1))[1:]


def route_from(points, spacing: float = SPACING) -> np.ndarray:
    """The route from the robot (the origin) through points (POINTS, 2), joined by straight
    lines, every `spacing` m and its end."""
    xy = np.vstack([np.zeros((1, 2)), np.asarray(points, dtype=float)])
    s = arc(xy)
    return along(xy, np.append(np.arange(0.0, s[-1], spacing), s[-1]))


def headings(xy: np.ndarray) -> np.ndarray:
    """The yaw of each point of a polyline (n, 2): along its segment to the next, the last
    as the one before it. RPP follows the positions and backs up to a carrot behind the
    robot; it does not turn to these (ADR 0025)."""
    step = np.diff(xy, axis=0)
    yaw = np.arctan2(step[:, 1], step[:, 0])
    return np.append(yaw, yaw[-1]) if len(yaw) else np.zeros(len(xy))


def label_of(xy, length: float, pose) -> np.ndarray | None:
    """The 2 POINTS coordinates (x1, y1, x2, ...) of a recorded route in odom, in the frame
    of the robot at pose (x, y, yaw); None for a route too short to have them."""
    route = recorded(xy, length)
    if route is None:
        return None
    return points_of(in_robot_frame(route, pose)).reshape(-1)
