"""Spawn the robot on flat ground in Gazebo and check sensors, frames and driving.

Run with colcon test, or directly:
    launch_test test/test_sim.launch.py
"""

import math
import time
import unittest
from pathlib import Path

import launch_testing
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

WORLD = Path(__file__).resolve().parent / 'worlds' / 'flat.sdf'
TIMEOUT = 60.0  # s; the first rendered frames are slow with CPU rendering


@pytest.mark.launch_test
def generate_test_description():
    gz = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', str(WORLD)], output='screen')
    spawn = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('offroad_description'), 'launch', 'spawn.launch.py']),
        launch_arguments={'z': '0.05'}.items())
    return LaunchDescription([
        gz,
        TimerAction(period=5.0, actions=[spawn]),
        launch_testing.actions.ReadyToTest(),
    ])


def matrix_from_quaternion(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class TestRobotInSim(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_robot_in_sim')
        cls.tf_buffer = Buffer()
        cls.tf_listener = TransformListener(cls.tf_buffer, cls.node)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait_for(self, msg_type, topic, timeout=TIMEOUT):
        received = []
        sub = self.node.create_subscription(msg_type, topic, received.append, 10)
        end = time.monotonic() + timeout
        while not received and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.node.destroy_subscription(sub)
        self.assertTrue(received, f'no message on {topic} within {timeout} s')
        return received[-1]

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def test_1_sensors_publish_with_urdf_frames(self):
        expected = {
            '/terrain_camera/points': (PointCloud2, 'terrain_camera_link'),
            '/imu/data': (Imu, 'imu_link'),
        }
        for topic, (msg_type, frame) in expected.items():
            with self.subTest(topic=topic):
                self.assertEqual(self.wait_for(msg_type, topic).header.frame_id, frame)
        # The lidar and the RGB-D camera are off by default (ADR 0009): nothing bridges
        # them, so Gazebo does not render them.
        for topic in ('/lidar/scan/points', '/camera/image', '/camera/depth_image'):
            with self.subTest(topic=topic):
                self.assertEqual(self.node.count_publishers(topic), 0)
        odom = self.wait_for(Odometry, '/odom')
        self.assertEqual(odom.header.frame_id, 'odom')
        self.assertEqual(odom.child_frame_id, 'base_footprint')

    def test_2_ground_is_at_base_footprint(self):
        """The terrain camera sees flat ground at z = 0 in base_footprint (issue #6)."""
        cloud = self.wait_for(PointCloud2, '/terrain_camera/points')
        frame = cloud.header.frame_id
        end = time.monotonic() + 10.0
        while not self.tf_buffer.can_transform('base_footprint', frame, rclpy.time.Time()):
            self.assertLess(time.monotonic(), end, f'no TF from {frame} to base_footprint')
            rclpy.spin_once(self.node, timeout_sec=0.1)
        tf = self.tf_buffer.lookup_transform('base_footprint', frame, rclpy.time.Time()).transform
        points = point_cloud2.read_points_numpy(cloud, field_names=('x', 'y', 'z'))
        points = points[np.isfinite(points).all(axis=1)]
        self.assertGreater(len(points), 1000)
        t = tf.translation
        ground = points @ matrix_from_quaternion(tf.rotation).T + [t.x, t.y, t.z]
        self.assertAlmostEqual(float(np.median(ground[:, 2])), 0.0, delta=0.02)
        # Points ahead of the robot: also checks that the cloud is x-forward.
        self.assertGreater(float(np.median(ground[:, 0])), 0.3)

    def test_3_drives_forward_and_stays_upright(self):
        start = self.wait_for(Odometry, '/odom').pose.pose.position
        pub = self.node.create_publisher(Twist, '/cmd_vel', 10)
        command = Twist()
        command.linear.x = 0.5
        end = time.monotonic() + 4.0
        while time.monotonic() < end:
            pub.publish(command)
            self.spin_for(0.1)
        pub.publish(Twist())
        self.spin_for(1.0)
        stop = self.wait_for(Odometry, '/odom').pose.pose.position
        # 0.5 m/s for 4 s of wall time; the simulator may run slower than real time.
        self.assertGreater(stop.x - start.x, 1.0)
        self.assertLess(abs(stop.y - start.y), 0.1)
        gravity = self.wait_for(Imu, '/imu/data').linear_acceleration
        tilt = math.degrees(math.acos(min(1.0, gravity.z / math.dist(
            (0, 0, 0), (gravity.x, gravity.y, gravity.z)))))
        self.assertLess(tilt, 5.0)
