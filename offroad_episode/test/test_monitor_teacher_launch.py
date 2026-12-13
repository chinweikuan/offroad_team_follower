"""The episode monitor with require_command and require_teacher_command: the episode
starts only once a command has arrived on /cmd_vel_raw and one on /teacher/cmd_vel too,
the teacher in shadow mode (ADR 0018), whichever comes last."""

import time
import unittest

import launch_testing
import pytest
import rclpy
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch_ros.actions import Node
from nav_msgs.msg import Odometry
from offroad_msgs.msg import (
    EpisodeStatus, Observation, Person, PersonArray, PersonDetectionArray,
)
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock

DT = 0.05  # s of simulated time per clock message


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        Node(package='offroad_episode', executable='episode_monitor',
             parameters=[{'use_sim_time': True, 'required_nodes': ['test_monitor_teacher'],
                          'require_command': True, 'require_teacher_command': True}]),
        launch_testing.actions.ReadyToTest(),
    ])


def clock(t):
    msg = Clock()
    msg.clock.sec, msg.clock.nanosec = int(t), int(round((t % 1) * 1e9))
    return msg


class TestMonitorTeacherCommand(unittest.TestCase):

    def test_starts_only_after_the_teachers_first_command(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_monitor_teacher')
            pubs = {name: node.create_publisher(kind, name, 10) for name, kind in [
                ('/clock', Clock), ('/odom', Odometry), ('/team/ground_truth', PersonArray),
                ('/team/detections', PersonDetectionArray), ('/observation', Observation),
                ('/cmd_vel_raw', Twist), ('/teacher/cmd_vel', Twist)]}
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
            people.people = [Person(id=0, state=Person.STATE_WALKING)]
            observation = Observation()
            observation.terrain_seen = [1.0] * 256

            # Every other input from 110 s, the method's first command at 112 s, the
            # teacher's at 115 s.
            t, inputs_from, method_from, command_from = 100.0, 110.0, 112.0, 115.0
            while t < 120.0:
                pubs['/clock'].publish(clock(t))
                if t >= inputs_from:
                    pubs['/odom'].publish(odom)
                    pubs['/team/ground_truth'].publish(people)
                    pubs['/team/detections'].publish(PersonDetectionArray())
                    pubs['/observation'].publish(observation)
                if t >= method_from:
                    pubs['/cmd_vel_raw'].publish(Twist())
                if t >= command_from:
                    pubs['/teacher/cmd_vel'].publish(Twist())
                rclpy.spin_once(node, timeout_sec=0.005)
                t = round(t + DT, 6)
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            rclpy.shutdown()

        running = [s for s in statuses if s.status == EpisodeStatus.STATUS_RUNNING]
        self.assertEqual(len(running), 1)
        self.assertGreaterEqual(running[0].start_time, command_from)
        self.assertLess(running[0].start_time, command_from + 1.0)
