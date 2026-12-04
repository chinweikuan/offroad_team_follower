"""Start the default world (real terrain) with the robot and check it on the slope.

- It stays upright and in place. Dropped level onto the 13.6 degree slope at the spawn
  point, it tipped over within 2 s (ADR 0005); world.launch.py starts it flat.
- Its state estimate matches the true pose (ADR 0006): /odom in 3D, and the IMU's roll
  and pitch against gravity, not against the tilted spawn pose.
"""

import math
import threading
import time
import unittest

import launch_testing
import pytest
import rclpy
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('offroad_worlds'), 'launch', 'world.launch.py'])),
        launch_testing.actions.ReadyToTest(),
    ])


def tilt_deg(q):
    """Angle between the body z axis and the vertical, from a quaternion."""
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))


class TestRobotOnRealTerrain(unittest.TestCase):

    def setUp(self):
        self.lock = threading.Lock()
        self.pose = None  # (sim time, x, y, tilt in degrees, z)
        self.node = Node()
        self.node.subscribe(Pose_V, '/world/terrain/pose/info', self.on_pose)

    def on_pose(self, msg):
        for p in msg.pose:
            if p.name == 'go2':
                with self.lock:
                    self.pose = (msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9,
                                 p.position.x, p.position.y, tilt_deg(p.orientation),
                                 p.position.z)

    def pose_at_sim_time(self, target, timeout=120.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                if self.pose is not None and self.pose[0] >= target:
                    return self.pose
            time.sleep(0.05)
        self.fail(f'no pose of go2 at sim time {target} s')

    def test_stays_upright_and_in_place(self):
        spawned = self.pose_at_sim_time(0.0)
        settled = self.pose_at_sim_time(spawned[0] + 3.0)
        later = self.pose_at_sim_time(settled[0] + 10.0)
        # The ground at the spawn point slopes 13.6 degrees; tipping over passes 30.
        self.assertLess(max(settled[3], later[3]), 20.0)
        self.assertLess(math.dist(spawned[1:3], later[1:3]), 0.05)

    def test_state_estimate_matches_the_true_pose(self):
        spawned = self.pose_at_sim_time(0.0)
        true = self.pose_at_sim_time(spawned[0] + 3.0)  # settled
        rclpy.init()
        try:
            node = rclpy.create_node('test_state_estimate')
            got = {}
            node.create_subscription(Odometry, '/odom', lambda m: got.setdefault('odom', m), 10)
            node.create_subscription(Imu, '/imu/data', lambda m: got.setdefault('imu', m), 10)
            end = time.monotonic() + 60.0
            while len(got) < 2 and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertEqual(len(got), 2, f'received only {list(got)}')
        finally:
            rclpy.shutdown()
        odom = got['odom'].pose.pose
        self.assertEqual((got['odom'].header.frame_id, got['odom'].child_frame_id),
                         ('odom', 'base_footprint'))
        # The robot stands still, so poses at slightly different times agree.
        self.assertAlmostEqual(odom.position.x, true[1], delta=0.01)
        self.assertAlmostEqual(odom.position.y, true[2], delta=0.01)
        self.assertAlmostEqual(odom.position.z, true[4], delta=0.01)
        self.assertAlmostEqual(tilt_deg(odom.orientation), true[3], delta=0.5)
        self.assertGreater(true[3], 10.0)  # the check is meaningful only on the slope
        self.assertAlmostEqual(tilt_deg(got['imu'].orientation), true[3], delta=0.5)
