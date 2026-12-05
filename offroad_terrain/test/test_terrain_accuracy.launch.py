"""On the real terrain, the terrain map must match the DEM it was built from.

The world's terrain is the Weasel Trail DEM, and odom is the world frame (ADR 0006), so
every mapped cell can be checked against the true ground height.
"""

import time
import unittest

import launch_testing
import numpy as np
import pytest
import rclpy
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from offroad_worlds.dem import DemTerrain


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('offroad_worlds'), 'launch', 'world.launch.py'])),
        TimerAction(period=8.0, actions=[IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('offroad_terrain'), 'launch', 'terrain_map.launch.py']))]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestTerrainAccuracy(unittest.TestCase):

    def test_elevation_matches_the_dem(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_terrain_accuracy')
            clouds = []
            node.create_subscription(PointCloud2, '/terrain/elevation_points', clouds.append, 10)
            end = time.monotonic() + 120.0
            # Wait for a map built from a few scans.
            while len(clouds) < 20 and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertGreaterEqual(len(clouds), 20, 'too few terrain maps')
        finally:
            rclpy.shutdown()
        cells = point_cloud2.read_points_numpy(clouds[-1], field_names=('x', 'y', 'z'))
        self.assertGreater(len(cells), 300, 'too few mapped cells')
        error = cells[:, 2] - DemTerrain().height(cells[:, 0], cells[:, 1])
        # Each cell keeps its highest point, so on slopes it reads a little high.
        self.assertLess(float(np.median(np.abs(error))), 0.05)
        self.assertLess(float(np.percentile(np.abs(error), 95)), 0.15)
