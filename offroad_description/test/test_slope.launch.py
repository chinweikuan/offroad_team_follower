"""The robot must not slide on a 25 degree slope with no command.

Regression test for the first simulation stand-in, whose frictionless balls carried most
of the weight: placed across a 10 or 25 degree slope, it slid away and kept speeding up.
(At 15 to 20 degrees it happened to hold, so those angles would not catch it.) 25 degrees
is also about the 90th percentile of real terrain slopes at Hubbard Brook (ADR 0002).

Odometry cannot show a slide (the wheels do not turn), so the test reads the model's true
pose from Gazebo.
"""

import math
import threading
import time
import unittest
from pathlib import Path

import launch_testing
import pytest
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

WORLD = Path(__file__).resolve().parent / 'worlds' / 'slope_25.sdf'


@pytest.mark.launch_test
def generate_test_description():
    gz = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', str(WORLD)], output='screen')
    spawn = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('offroad_description'), 'launch', 'spawn.launch.py']),
        launch_arguments={'z': '0.05', 'yaw': str(math.pi / 2)}.items())
    return LaunchDescription([
        gz,
        TimerAction(period=5.0, actions=[spawn]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestNoSlideOnSlope(unittest.TestCase):

    def setUp(self):
        self.lock = threading.Lock()
        self.pose = None  # (sim time, x, y)
        self.node = Node()
        self.node.subscribe(Pose_V, '/world/slope/pose/info', self.on_pose)

    def on_pose(self, msg):
        for p in msg.pose:
            if p.name == 'go2':
                with self.lock:
                    self.pose = (msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9,
                                 p.position.x, p.position.y)

    def pose_at_sim_time(self, target, timeout=120.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                if self.pose is not None and self.pose[0] >= target:
                    return self.pose
            time.sleep(0.05)
        self.fail(f'no pose of go2 at sim time {target} s')

    def test_stays_put_across_the_slope(self):
        spawned = self.pose_at_sim_time(0.0)
        # Let it settle for 5 s of simulated time, then watch for 10 s.
        settled = self.pose_at_sim_time(spawned[0] + 5.0)
        later = self.pose_at_sim_time(settled[0] + 10.0)
        moved = math.dist(settled[1:], later[1:])
        self.assertLess(moved, 0.05, f'slid {moved:.3f} m in 10 s')
