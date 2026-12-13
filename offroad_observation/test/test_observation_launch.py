"""The observation launch (terrain-only costmap and builder), without a simulator.

The robot stands at (1, 2) facing +y. The test publishes its odometry and transform, a
12 x 12 m terrain map around it with a small ledge 3 m ahead and an unseen patch behind,
detections and the leader's true position, and that the episode runs, and checks the
observation, the leader's path among it.
"""

import math
import time
import unittest

import launch_testing
import numpy as np
import pytest
import rclpy
from grid_map_msgs.msg import GridMap
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry
from offroad_follower.path import KEEP_BEHIND
from offroad_msgs.msg import (
    EpisodeStatus, Observation, Person, PersonArray, PersonDetection,
    PersonDetectionArray,
)
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32MultiArray, MultiArrayDimension

X, Y, YAW = 1.0, 2.0, math.pi / 2
RESOLUTION, LENGTH = 0.15, 12.0
SIZE, CELL = 16, 0.75


def to_world(forward, left):
    c, s = math.cos(YAW), math.sin(YAW)
    return X + c * forward - s * left, Y + s * forward + c * left


def robot_frame(xs, ys):
    c, s = math.cos(YAW), math.sin(YAW)
    dx, dy = xs - X, ys - Y
    return c * dx + s * dy, -s * dx + c * dy


def terrain_map():
    n = round(LENGTH / RESOLUTION)
    xs = X + LENGTH / 2 - (np.arange(n) + 0.5) * RESOLUTION
    ys = Y + LENGTH / 2 - (np.arange(n) + 0.5) * RESOLUTION
    wx, wy = np.meshgrid(xs, ys, indexing='ij')
    forward, left = robot_frame(wx, wy)
    layers = {
        'elevation': np.zeros((n, n)), 'slope': np.zeros((n, n)),
        'step': np.zeros((n, n)), 'obstacle': np.full((n, n), np.nan)}
    ledge = (forward > 3.15) & (forward < 3.45) & (left > 0.15) & (left < 0.45)
    layers['step'][ledge] = 0.3
    unseen = (forward > -4.5) & (forward < -3.0) & (np.abs(left) < 0.75)
    layers['elevation'][unseen] = np.nan
    layers['slope'][unseen] = np.nan

    msg = GridMap()
    msg.header.frame_id = 'odom'
    msg.info.resolution = RESOLUTION
    msg.info.length_x = msg.info.length_y = n * RESOLUTION
    msg.info.pose.position.x, msg.info.pose.position.y = X, Y
    msg.layers = list(layers)
    msg.basic_layers = ['elevation']
    for values in layers.values():
        array = Float32MultiArray()
        array.layout.dim = [
            MultiArrayDimension(label='column_index', size=n, stride=n * n),
            MultiArrayDimension(label='row_index', size=n, stride=n)]
        array.data = values.astype(np.float32).flatten(order='F').tolist()
        msg.data.append(array)
    return msg


def odometry():
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = 'odom', 'base_footprint'
    msg.pose.pose.position.x, msg.pose.pose.position.y = X, Y
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(YAW / 2), math.cos(YAW / 2)
    msg.twist.twist.linear.x, msg.twist.twist.angular.z = 0.4, 0.1
    return msg


def people():
    msg = PersonArray()
    msg.header.frame_id = 'odom'
    leader = Person(id=0)
    leader.position.x, leader.position.y = to_world(12.0, -1.0)
    msg.people = [leader]
    return msg


def detections():
    msg = PersonDetectionArray()
    msg.header.frame_id = 'base_footprint'
    msg.detections = [PersonDetection(id=2, zone=PersonDetection.ZONE_NEAR, x=1.5, y=-2.0),
                      PersonDetection(id=7, zone=PersonDetection.ZONE_FAR, x=9.0, y=0.0)]
    return msg


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        Node(package='tf2_ros', executable='static_transform_publisher', arguments=[
            '--frame-id', 'odom', '--child-frame-id', 'base_footprint',
            '--x', str(X), '--y', str(Y), '--yaw', str(YAW)]),
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('offroad_observation'), 'launch', 'observation.launch.py']),
            launch_arguments={'use_sim_time': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


def cell(forward, left):
    return math.floor(forward / CELL + SIZE / 2) * SIZE + math.floor(left / CELL + SIZE / 2)


class TestObservation(unittest.TestCase):

    def test_observation(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_observation')
            publishers = [
                (node.create_publisher(GridMap, '/terrain/grid_map', 1), terrain_map()),
                (node.create_publisher(Odometry, '/odom', 10), odometry()),
                (node.create_publisher(PersonArray, '/team/ground_truth', 10), people()),
                (node.create_publisher(PersonDetectionArray, '/team/detections', 10),
                 detections()),
            ]
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_publisher(EpisodeStatus, '/episode/status', latched).publish(
                EpisodeStatus(status=EpisodeStatus.STATUS_RUNNING, start_time=1.0))
            received = []
            node.create_subscription(Observation, '/observation', received.append, 10)
            end = time.monotonic() + 60.0
            obs = None
            while time.monotonic() < end:
                for publisher, msg in publishers:
                    publisher.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.1)
                # Once the costmap has the terrain, the ledge is in the observation.
                if (received and max(received[-1].terrain_cost) == 254
                        and received[-1].leader_path_x):
                    obs = received[-1]
                    break
            self.assertIsNotNone(obs, 'no observation with the terrain and the path in it')
        finally:
            rclpy.shutdown()

        self.assertEqual(obs.header.frame_id, 'base_footprint')
        self.assertAlmostEqual(obs.linear_velocity, 0.4, places=5)
        self.assertAlmostEqual(obs.angular_velocity, 0.1, places=5)
        self.assertAlmostEqual(obs.roll, 0.0, places=5)
        self.assertAlmostEqual(obs.pitch, 0.0, places=5)
        self.assertAlmostEqual(obs.leader_x, 12.0, places=4)
        self.assertAlmostEqual(obs.leader_y, -1.0, places=4)

        # Slots in member_ids order; id 7 is not a member and is left out.
        self.assertEqual([m.id for m in obs.members], [1, 2, 3])
        self.assertEqual([m.detected for m in obs.members], [False, True, False])
        self.assertEqual(obs.members[1].zone, PersonDetection.ZONE_NEAR)
        self.assertAlmostEqual(obs.members[1].x, 1.5, places=5)
        self.assertAlmostEqual(obs.members[1].y, -2.0, places=5)

        cost = np.asarray(obs.terrain_cost)
        seen = np.asarray(obs.terrain_seen)
        self.assertEqual(cost[cell(3.3, 0.3)], 254, 'the ledge')
        # The cell behind the ledge's, 0.15 m from it: inflation would make it 253.
        self.assertEqual(cost[cell(2.6, 0.3)], 0, 'no inflation')
        self.assertEqual(np.count_nonzero(cost), 1)
        self.assertEqual(seen[cell(-3.5, 0.3)], 0.0, 'the unseen patch')
        self.assertEqual(seen[cell(-3.5, -0.3)], 0.0, 'the unseen patch')
        self.assertEqual(seen[cell(2.0, 0.3)], 1.0)

        # The leader's path, as the baseline starts it: KEEP_BEHIND behind the robot, away
        # from the nearest person, then through the robot and everyone seen ahead in
        # order to the leader, every detection but the leader's (offroad_follower).
        path = np.stack([obs.leader_path_x, obs.leader_path_y], axis=-1)
        back = -KEEP_BEHIND * np.array([1.5, -2.0]) / 2.5
        np.testing.assert_allclose(path[0], back, atol=1e-4)
        np.testing.assert_allclose(path[-1], [12.0, -1.0], atol=1e-4)
        for corner in ([0.0, 0.0], [1.5, -2.0], [9.0, 0.0]):
            self.assertLess(np.min(np.hypot(*(path - corner).T)), 1e-4)
        self.assertTrue(np.all(np.hypot(*np.diff(path, axis=0).T) <= 1.0 + 1e-4))
