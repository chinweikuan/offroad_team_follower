"""The episode monitor without a simulator: the test drives /clock and the inputs.

The robot stands still while the leader walks 25 m away: the episode starts once every
input has arrived, and ends stuck 30 s after the warm-up.
"""

import time
import unittest

import launch_testing
import pytest
import rclpy
from launch import LaunchDescription
from launch_ros.actions import Node
from nav_msgs.msg import Odometry
from offroad_msgs.msg import (
    EpisodeStatus, Observation, Person, PersonArray, PersonDetectionArray,
)
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock

from offroad_episode.ending import STUCK_TIME
from offroad_team.team import WARMUP

DT = 0.05  # s of simulated time per clock message


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        Node(package='offroad_episode', executable='episode_monitor',
             parameters=[{'use_sim_time': True, 'required_nodes': ['test_monitor']}]),
        launch_testing.actions.ReadyToTest(),
    ])


def clock(t):
    msg = Clock()
    msg.clock.sec, msg.clock.nanosec = int(t), int(round((t % 1) * 1e9))
    return msg


class TestMonitor(unittest.TestCase):

    def test_starts_when_ready_and_ends_stuck(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_monitor')
            pubs = {name: node.create_publisher(kind, name, 10) for name, kind in [
                ('/clock', Clock), ('/odom', Odometry), ('/team/ground_truth', PersonArray),
                ('/team/detections', PersonDetectionArray), ('/observation', Observation)]}
            statuses = []
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(EpisodeStatus, '/episode/status', statuses.append, latched)
            deadline = time.monotonic() + 30.0
            while not statuses and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)

            odom = Odometry()
            odom.pose.pose.orientation.w = 1.0
            people = PersonArray()
            people.header.frame_id = 'odom'
            leader = Person(id=0, state=Person.STATE_WALKING)
            leader.position.x = 25.0
            people.people = [leader]
            observation = Observation()
            observation.terrain_seen = [1.0] * 256

            t, inputs_from = 100.0, 110.0  # the inputs arrive 10 s after the clock starts
            while t < 200.0 and not any(s.status == EpisodeStatus.STATUS_ENDED
                                        for s in statuses):
                pubs['/clock'].publish(clock(t))
                if t >= inputs_from:
                    pubs['/odom'].publish(odom)
                    pubs['/team/ground_truth'].publish(people)
                    pubs['/team/detections'].publish(PersonDetectionArray())
                    pubs['/observation'].publish(observation)
                rclpy.spin_once(node, timeout_sec=0.005)
                t = round(t + DT, 6)
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            rclpy.shutdown()

        self.assertEqual(statuses[0].status, EpisodeStatus.STATUS_WAITING)
        running = [s for s in statuses if s.status == EpisodeStatus.STATUS_RUNNING]
        self.assertEqual(len(running), 1)
        start = running[0].start_time
        self.assertGreaterEqual(start, inputs_from)
        self.assertLess(start, inputs_from + 1.0)
        ended = [s for s in statuses if s.status == EpisodeStatus.STATUS_ENDED]
        self.assertEqual(len(ended), 1)
        self.assertEqual(ended[0].end, EpisodeStatus.END_STUCK)
        self.assertTrue(ended[0].failure)
        self.assertEqual(ended[0].start_time, start)
        at = ended[0].header.stamp.sec + ended[0].header.stamp.nanosec * 1e-9
        self.assertAlmostEqual(at - start, WARMUP + STUCK_TIME, delta=0.3)
