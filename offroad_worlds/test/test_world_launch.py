"""Start the default world (real terrain) with the robot and check it stays upright.

Dropped level onto the 13.6 degree slope at the spawn point, the robot tipped over
within 2 s (ADR 0005). world.launch.py now starts it flat on the ground.
"""

import math
import threading
import time
import unittest

import launch_testing
import pytest
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('offroad_worlds'), 'launch', 'world.launch.py'])),
        launch_testing.actions.ReadyToTest(),
    ])


class TestRobotOnRealTerrain(unittest.TestCase):

    def setUp(self):
        self.lock = threading.Lock()
        self.pose = None  # (sim time, x, y, tilt in degrees)
        self.node = Node()
        self.node.subscribe(Pose_V, '/world/terrain/pose/info', self.on_pose)

    def on_pose(self, msg):
        for p in msg.pose:
            if p.name == 'go2':
                q = p.orientation
                tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))
                with self.lock:
                    self.pose = (msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9,
                                 p.position.x, p.position.y, tilt)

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
