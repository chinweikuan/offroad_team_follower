"""On the real terrain, the teacher's map is the DEM, and agrees with the map from point
clouds where that one has seen the ground (ADR 0018).

The teacher's elevation is checked cell by cell against offroad_worlds' DemTerrain, the
Python reading of the same DEM, which is also what the world's mesh is built from. Where
both maps have a cell, they are compared as the terrain accuracy test compares the map
from point clouds with the DEM. Nobody walks here; people are checked in the unit tests.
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
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from offroad_worlds.dem import DemTerrain


def launch(package, name):
    return IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(package), 'launch', name]))


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        launch('offroad_worlds', 'world.launch.py'),
        TimerAction(period=8.0, actions=[
            launch('offroad_terrain', 'terrain_map.launch.py'),
            launch('offroad_terrain', 'teacher_terrain_map.launch.py'),
        ]),
        launch_testing.actions.ReadyToTest(),
    ])


def cells(msg: GridMap) -> dict:
    """{(x, y) of the cell's center, rounded to the millimeter: {layer: value}}."""
    info = msg.info
    rows = round(info.length_x / info.resolution)
    cols = round(info.length_y / info.resolution)
    layers = {}
    for name, array in zip(msg.layers, msg.data):
        # grid_map stores its matrices column by column, starting at the start index.
        m = np.asarray(array.data, dtype=np.float32).reshape(cols, rows).T
        layers[name] = np.roll(m, (-msg.outer_start_index, -msg.inner_start_index), (0, 1))
    i, j = np.meshgrid(np.arange(rows), np.arange(cols), indexing='ij')
    # Index (0, 0) is the corner at +x, +y.
    x = info.pose.position.x + info.length_x / 2 - (i + 0.5) * info.resolution
    y = info.pose.position.y + info.length_y / 2 - (j + 0.5) * info.resolution
    out = {}
    for k in zip(*np.nonzero(np.isfinite(layers['elevation']))):
        out[(round(float(x[k]), 3), round(float(y[k]), 3))] = {
            name: float(layer[k]) for name, layer in layers.items()}
    return out


class TestTeacherTerrainMap(unittest.TestCase):

    def test_teacher_map_is_the_dem_and_agrees_with_the_seen_ground(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_teacher_terrain_map')
            camera, teacher = [], []
            node.create_subscription(GridMap, '/terrain/grid_map', camera.append, 10)
            node.create_subscription(GridMap, '/teacher/terrain/grid_map', teacher.append, 10)
            end = time.monotonic() + 120.0
            # A map from point clouds built from a few scans.
            while (len(camera) < 20 or len(teacher) < 20) and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertGreaterEqual(len(camera), 20, 'too few maps from point clouds')
            self.assertGreaterEqual(len(teacher), 20, 'too few teacher maps')
        finally:
            rclpy.shutdown()

        last = teacher[-1]
        self.assertEqual(last.header.frame_id, 'odom')
        self.assertTrue(set(last.layers) >= {'elevation', 'slope', 'step', 'obstacle'})
        ours = cells(last)
        self.assertEqual(len(ours), 80 * 80, 'the teacher knows every cell')

        xy = np.array(list(ours))
        dem = DemTerrain().height(xy[:, 0], xy[:, 1])
        elevation = np.array([c['elevation'] for c in ours.values()])
        self.assertLess(float(np.max(np.abs(elevation - dem))), 1e-3)
        self.assertTrue(all(math.isnan(c['obstacle']) for c in ours.values()), 'nobody here')

        seen = cells(camera[-1])
        both = [k for k in seen if k in ours]
        self.assertGreater(len(both), 300, 'too few cells in both maps')
        d_elevation = np.array([seen[k]['elevation'] - ours[k]['elevation'] for k in both])
        d_slope = np.degrees([seen[k]['slope'] - ours[k]['slope'] for k in both])
        e, s = np.abs(d_elevation), np.abs(d_slope)
        print(f'{len(both)} cells in both: elevation off by {np.median(e):.3f} m (median), '
              f'{np.percentile(e, 95):.3f} m (95th percentile); slope by '
              f'{np.median(s):.2f} and {np.percentile(s, 95):.2f} degrees')
        # Measured with a reference implementation (phase 2.e): 810 cells, elevation off
        # by 5 mm (median) and 2.3 cm (95th percentile), slope by 0.39 and 2.2 degrees.
        # A grid half a cell off, or the nearest DEM point instead of interpolation, puts
        # cells about 4 cm off on the trail's 28 degree slopes.
        self.assertLess(float(np.median(np.abs(d_elevation))), 0.02)
        self.assertLess(float(np.percentile(np.abs(d_elevation), 95)), 0.06)
        self.assertLess(float(np.median(np.abs(d_slope))), 1.0)
        self.assertLess(float(np.percentile(np.abs(d_slope), 95)), 5.0)
