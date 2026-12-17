"""The recorder's routes (ADR 0023): the whole of the teacher's longest route is kept."""

import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from offroad_observation.recorder_node import ROUTE_SPACING, resampled_route


def path(xy):
    msg = Path()
    for x, y in xy:
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        msg.poses.append(pose)
    return msg


def test_a_22_m_route_is_kept_to_its_end():
    points, length, _ = resampled_route(path([(0, 0), (22, 0)]))
    assert length == 22.0
    kept = points[np.isfinite(points[:, 0])]
    assert len(kept) == 89 and kept[-1, 0] == 22.0     # 0 to 22 m every 0.25 m
    assert np.allclose(np.diff(kept[:, 0]), ROUTE_SPACING)
    assert np.isnan(points[89:]).all()


def test_no_route_is_all_nan():
    points, length, _ = resampled_route(path([]))
    assert length == 0.0 and np.isnan(points).all()
