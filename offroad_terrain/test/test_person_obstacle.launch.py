"""A person in front of the robot must become an obstacle, not terrain (known issue #4).

A static 1.7 m column stands on the real terrain 3 m ahead of the robot. The terrain map
must put it in the obstacle layer and keep the elevation around it at the true ground.
"""

import time
import unittest

import launch_testing
import numpy as np
import pytest
import rclpy
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from offroad_worlds.dem import DemTerrain

PERSON_X, PERSON_Y, RADIUS, HEIGHT = 3.0, 0.0, 0.25, 1.7

PERSON_SDF = f"""<sdf version="1.10"><model name="person"><static>true</static><link name="body">
<collision name="c"><geometry><cylinder><radius>{RADIUS}</radius><length>{HEIGHT}</length></cylinder></geometry></collision>
<visual name="v"><geometry><cylinder><radius>{RADIUS}</radius><length>{HEIGHT}</length></cylinder></geometry></visual>
</link></model></sdf>"""


@pytest.mark.launch_test
def generate_test_description():
    ground = float(DemTerrain().height(np.array(PERSON_X), np.array(PERSON_Y)))
    person = ExecuteProcess(cmd=[
        'ros2', 'run', 'ros_gz_sim', 'create', '-string', PERSON_SDF, '-name', 'person',
        '-x', str(PERSON_X), '-y', str(PERSON_Y), '-z', str(ground + HEIGHT / 2)])
    return LaunchDescription([
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('offroad_worlds'), 'launch', 'world.launch.py'])),
        TimerAction(period=6.0, actions=[person]),
        TimerAction(period=8.0, actions=[IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('offroad_terrain'), 'launch', 'terrain_map.launch.py']))]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestPersonObstacle(unittest.TestCase):

    def test_person_is_an_obstacle_not_terrain(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_person_obstacle')
            latest = {}
            for topic in ('/terrain/elevation_points', '/terrain/obstacle_points'):
                node.create_subscription(
                    PointCloud2, topic, lambda m, t=topic: latest.__setitem__(t, m), 10)
            count = 0
            end = time.monotonic() + 120.0
            while count < 30 and time.monotonic() < end:  # a map built from a few scans
                rclpy.spin_once(node, timeout_sec=0.1)
                count = len(latest) and count + 1
            self.assertEqual(len(latest), 2, f'received only {list(latest)}')
        finally:
            rclpy.shutdown()
        terrain = DemTerrain()

        obstacles = point_cloud2.read_points_numpy(
            latest['/terrain/obstacle_points'], field_names=('x', 'y', 'z'))
        near = np.hypot(obstacles[:, 0] - PERSON_X, obstacles[:, 1] - PERSON_Y) < RADIUS + 0.2
        self.assertGreater(int(near.sum()), 3, 'the person is not in the obstacle layer')
        self.assertEqual(int((~near).sum()), 0, 'obstacles where there is only terrain')

        cells = point_cloud2.read_points_numpy(
            latest['/terrain/elevation_points'], field_names=('x', 'y', 'z'))
        error = cells[:, 2] - terrain.height(cells[:, 0], cells[:, 1])
        self.assertLess(float(np.abs(error).max()), 0.15, 'the person left a block in the terrain')
