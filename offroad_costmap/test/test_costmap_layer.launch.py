"""The terrain layer inside a real Nav2 costmap, fed a terrain map with known cells.

No simulator: the test publishes a 6 x 6 m terrain map around the robot with a patch of
each kind of cell, and reads the costs back from /costmap/costmap_raw. This checks the
plugin's loading, parameters, frames and sampling; terrainCost's rules have their own
unit tests.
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
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_msgs.msg import Costmap
from std_msgs.msg import Float32MultiArray, MultiArrayDimension

RESOLUTION, LENGTH = 0.15, 6.0
NAN = float('nan')

# Patches of 0.9 x 0.9 m: (center x, center y, observed, slope in degrees, step, obstacle)
PATCHES = {
    'gentle slope': (1.5, 1.5, True, 5.0, 0.0, NAN),
    'medium slope': (1.5, -1.5, True, 20.0, 0.0, NAN),
    'steep slope': (-1.5, 1.5, True, 40.0, 0.0, NAN),
    'unseen': (-1.5, -1.5, False, NAN, 0.0, NAN),
    'hidden drop': (2.4, 0.0, False, NAN, 0.5, NAN),
    'person': (-2.4, 0.0, False, NAN, 0.0, 1.7),
    'ledge': (0.0, 2.4, True, 0.0, 0.3, NAN),
}
EXPECTED = {
    'gentle slope': lambda cost: cost == 0,
    'medium slope': lambda cost: 80 <= cost <= 125,  # 10 of the 25 degrees from 10 to 35: 101
    'steep slope': lambda cost: cost == 254,
    'unseen': lambda cost: cost == 255,  # left to Nav2, which tracks unknown space here
    'hidden drop': lambda cost: cost == 254,
    'person': lambda cost: cost == 254,
    'ledge': lambda cost: cost == 254,
}


def terrain_map():
    """A GridMap message: flat observed ground with the patches above."""
    n = round(LENGTH / RESOLUTION)
    # Cell (row, col) of a grid map with default start index lies at
    # x = length/2 - (row + 0.5) * resolution, y = length/2 - (col + 0.5) * resolution.
    x = LENGTH / 2 - (np.arange(n) + 0.5) * RESOLUTION
    xs, ys = np.meshgrid(x, x, indexing='ij')
    layers = {
        'elevation': np.zeros((n, n)), 'slope': np.zeros((n, n)),
        'step': np.zeros((n, n)), 'obstacle': np.full((n, n), NAN)}
    for cx, cy, observed, slope, step, obstacle in PATCHES.values():
        inside = (np.abs(xs - cx) < 0.45) & (np.abs(ys - cy) < 0.45)
        layers['elevation'][inside] = 0.0 if observed else NAN
        layers['slope'][inside] = math.radians(slope) if observed else NAN
        layers['step'][inside] = step
        layers['obstacle'][inside] = obstacle

    msg = GridMap()
    msg.header.frame_id = 'odom'
    msg.info.resolution = RESOLUTION
    msg.info.length_x = msg.info.length_y = n * RESOLUTION
    msg.layers = list(layers)
    msg.basic_layers = ['elevation']
    for values in layers.values():
        array = Float32MultiArray()
        array.layout.dim = [
            MultiArrayDimension(label='column_index', size=n, stride=n * n),
            MultiArrayDimension(label='row_index', size=n, stride=n)]
        array.data = values.astype(np.float32).flatten(order='F').tolist()  # column-major
        msg.data.append(array)
    return msg


@pytest.mark.launch_test
def generate_test_description():
    config = PathJoinSubstitution([FindPackageShare('offroad_costmap'), 'config', 'costmap.yaml'])
    # The shipped configuration, without inflation (it would raise costs next to lethal
    # cells) and with unknown space tracked (so unseen cells stay 255, not 0).
    overrides = {'use_sim_time': False, 'plugins': ['terrain_layer'], 'track_unknown_space': True}
    return LaunchDescription([
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'odom', '--child-frame-id', 'base_footprint']),
        Node(package='nav2_costmap_2d', executable='nav2_costmap_2d', name='costmap',
             namespace='costmap', output='screen', parameters=[config, overrides]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_costmap', output='screen',
             parameters=[{'autostart': True, 'bond_timeout': 0.0,
                         'node_names': ['costmap/costmap']}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestCostmapLayer(unittest.TestCase):

    def test_costs_of_known_cells(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_costmap_layer')
            publisher = node.create_publisher(GridMap, '/terrain/grid_map', 1)
            received = []
            node.create_subscription(Costmap, '/costmap/costmap_raw', received.append, 1)
            message = terrain_map()
            end = time.monotonic() + 60.0
            costmap = None
            while time.monotonic() < end:
                publisher.publish(message)
                rclpy.spin_once(node, timeout_sec=0.2)
                # A costmap published after the terrain map arrived has the person in it.
                if received and self.cost_at(received[-1], -2.4, 0.0) == 254:
                    costmap = received[-1]
                    break
            self.assertIsNotNone(costmap, 'no costmap with the terrain layer in it')
        finally:
            rclpy.shutdown()

        for name, (cx, cy, *_) in PATCHES.items():
            for dx, dy in ((0, 0), (0.25, 0.25), (-0.25, -0.25)):
                cost = self.cost_at(costmap, cx + dx, cy + dy)
                self.assertTrue(EXPECTED[name](cost), f'{name}: cost {cost}')
        self.assertEqual(self.cost_at(costmap, 0.5, 0.0), 0, 'flat ground')
        self.assertEqual(self.cost_at(costmap, 5.0, 5.0), 255, 'outside the terrain map')

    @staticmethod
    def cost_at(costmap, x, y):
        meta = costmap.metadata
        i = math.floor((x - meta.origin.position.x) / meta.resolution)
        j = math.floor((y - meta.origin.position.y) / meta.resolution)
        return costmap.data[j * meta.size_x + i]
