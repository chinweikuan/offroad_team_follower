"""The team in Gazebo: one cylinder per person, following /team/ground_truth.

Starts the default world and the team (S1, testing seed 100000) and compares the
cylinders' poses from Gazebo with the published positions once the team walks.
"""

import threading
import time
import unittest

import launch_testing
import pytest
import rclpy
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from offroad_msgs.msg import PersonArray

from offroad_team.team import WARMUP

HEIGHT = 1.7  # m, the cylinders'


@pytest.mark.launch_test
def generate_test_description():
    def include(package, name, arguments=None):
        return IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare(package), 'launch', name]),
            launch_arguments=(arguments or {}).items())

    return LaunchDescription([
        include('offroad_worlds', 'world.launch.py'),
        include('offroad_team', 'team.launch.py', {'scenario': 'S1', 'seed': '100000'}),
        launch_testing.actions.ReadyToTest(),
    ])


def stamp(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class TestCylinders(unittest.TestCase):

    def test_cylinders_follow_the_team(self):
        lock = threading.Lock()
        cylinders = []  # (sim time, {name: (x, y, z)})

        def on_pose(msg):
            poses = {p.name: (p.position.x, p.position.y, p.position.z)
                     for p in msg.pose if p.name.startswith('person_')}
            if poses:
                with lock:
                    cylinders.append((msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9,
                                      poses))

        gz = GzNode()
        gz.subscribe(Pose_V, '/world/terrain/pose/info', on_pose)
        rclpy.init()
        try:
            node = rclpy.create_node('test_cylinders')
            people = []
            node.create_subscription(PersonArray, '/team/ground_truth', people.append, 100)
            # Wait until the team has walked for a few seconds after the warm-up.
            deadline = time.monotonic() + 120.0
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if people and stamp(people[-1].header) > stamp(people[0].header) + WARMUP + 5.0:
                    break
            self.assertTrue(people, 'no /team/ground_truth')
            target = people[-1]
            # A cylinder pose at or after the target time.
            match = None
            while time.monotonic() < deadline and match is None:
                rclpy.spin_once(node, timeout_sec=0.1)
                with lock:
                    match = next((c for c in cylinders if c[0] >= stamp(target.header)
                                  and len(c[1]) == 4), None)
            self.assertIsNotNone(match, 'no cylinder poses from Gazebo')
        finally:
            rclpy.shutdown()

        moved = [abs(a.position.x - b.position.x) + abs(a.position.y - b.position.y)
                 for a, b in zip(target.people, people[0].people)]
        self.assertGreater(max(moved), 1.0, 'the team walks')
        for p in target.people:
            x, y, z = match[1][f'person_{p.id}']
            # Gazebo may be a step or two ahead: at 0.8 m/s that is under 0.2 m.
            self.assertAlmostEqual(x, p.position.x, delta=0.2)
            self.assertAlmostEqual(y, p.position.y, delta=0.2)
            self.assertAlmostEqual(z - HEIGHT / 2, p.position.z, delta=0.2)
