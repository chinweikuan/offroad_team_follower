"""The team node without a simulator: the test drives /clock and holds the robot still.

S2 on testing seed 100000: the leader stops in the event's window. The node must follow
simulated time step for step, so its people match the plain Python episode run for the
same number of steps.
"""

import math
import time
import unittest

import launch_testing
import pytest
import rclpy
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from offroad_msgs.msg import Person, PersonArray, TeamEvent
from offroad_worlds.dem import DemTerrain
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import MarkerArray

from offroad_team.episode import make_episode
from offroad_team.scenarios import WINDOW_OPEN
from offroad_team.team import DT, WARMUP
from offroad_team.trail import Trail

SCENARIO, SEED = 'S2', 100_000
TERRAIN = DemTerrain()
TRAIL = Trail(TERRAIN.trail)
ROBOT = make_episode(TRAIL, SCENARIO, SEED).robot_start
END = WARMUP + WINDOW_OPEN[1] + 5.0  # s of simulated time: past the latest event start


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        Node(package='tf2_ros', executable='static_transform_publisher', arguments=[
            '--frame-id', 'odom', '--child-frame-id', 'base_footprint',
            '--x', str(ROBOT.x), '--y', str(ROBOT.y), '--yaw', str(ROBOT.yaw)]),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('offroad_team'), 'launch', 'team.launch.py']),
            launch_arguments={'scenario': SCENARIO, 'seed': str(SEED),
                              'gazebo': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


def stamp(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class TestTeamNode(unittest.TestCase):

    def test_team(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_team')
            clock_pub = node.create_publisher(Clock, '/clock', 10)
            people, events, markers = [], [], []
            node.create_subscription(PersonArray, '/team/ground_truth', people.append, 100)
            node.create_subscription(MarkerArray, '/team/markers', markers.append, 100)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(TeamEvent, '/team/event', events.append, latched)
            deadline = time.monotonic() + 30.0
            while node.count_subscribers('/clock') < 2 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)  # the team node and this one
            self.assertGreaterEqual(node.count_subscribers('/clock'), 1, 'no team node')

            sim = 0.0
            while sim < END:
                msg = Clock()
                msg.clock.sec, msg.clock.nanosec = int(sim), int(round((sim % 1) * 1e9))
                clock_pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.002)
                sim = round(sim + DT / 2, 6)  # two clock messages per step
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            rclpy.shutdown()

        self.assertGreater(len(people), 100)
        first = people[0]
        self.assertEqual(first.header.frame_id, 'odom')
        self.assertEqual(sorted(p.id for p in first.people), [0, 1, 2, 3])
        for p in first.people:
            ground = float(TERRAIN.height(p.position.x, p.position.y))
            self.assertAlmostEqual(p.position.z, ground, places=4)
            self.assertEqual(p.state, Person.STATE_STOPPED)  # the warm-up
        self.assertEqual(len(markers[-1].markers), 4)

        # Nobody moves in the warm-up.
        start = stamp(first)
        warm = [m for m in people if stamp(m) < start + WARMUP - 1e-6]
        self.assertGreater(len(warm), 10)
        for m in warm:
            for a, b in zip(m.people, first.people):
                self.assertEqual((a.position.x, a.position.y), (b.position.x, b.position.y))

        # Step for step the same as the plain Python episode, which ignores the robot in S2.
        last = people[-1]
        steps = math.floor((stamp(last) - start) / DT + 1e-6)
        episode = make_episode(TRAIL, SCENARIO, SEED)
        for _ in range(steps):
            episode.step(None)
        expected = {p.id: xy for p, xy in zip(episode.team.people, episode.team.positions())}
        for p in last.people:
            self.assertAlmostEqual(p.position.x, expected[p.id][0], places=6)
            self.assertAlmostEqual(p.position.y, expected[p.id][1], places=6)

        # The event: pending from the start, then the leader stops in the window.
        self.assertEqual((events[0].scenario, events[0].seed), (SCENARIO, SEED))
        self.assertEqual(events[0].status, TeamEvent.STATUS_PENDING)
        active = [e for e in events if e.status == TeamEvent.STATUS_ACTIVE]
        self.assertEqual(len(active), 1)
        self.assertEqual(list(active[0].person_ids), [0])
        self.assertGreaterEqual(active[0].start_time, WINDOW_OPEN[0])
        self.assertLessEqual(active[0].start_time, WINDOW_OPEN[1] + DT)
        stopped = [m for m in people
                   if stamp(m) > start + WARMUP + active[0].start_time + 2.0]
        self.assertTrue(stopped)
        self.assertTrue(all(m.people[0].state == Person.STATE_STOPPED for m in stopped))
