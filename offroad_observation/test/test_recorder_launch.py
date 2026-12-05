"""The episode recorder saves aligned rows when it is stopped."""

import math
import tempfile
import time
import unittest
from pathlib import Path

import launch_testing
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch_ros.actions import Node
from nav_msgs.msg import Odometry
from offroad_msgs.msg import MemberObservation, Observation, Person, PersonArray

from offroad_observation import vector

OUTPUT = Path(tempfile.mkdtemp(prefix='offroad_recorder_test_'))
ROWS = 20


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        Node(package='offroad_observation', executable='episode_recorder',
             parameters=[{'use_sim_time': False, 'output_dir': str(OUTPUT),
                          'episode': 'test'}]),
        launch_testing.actions.ReadyToTest(),
    ])


def observation(k):
    msg = Observation()
    msg.header.stamp.sec = 100 + k
    msg.linear_velocity = 0.1 * k
    msg.leader_x, msg.leader_y = 10.0, float(k)
    msg.members = [MemberObservation(id=1, detected=True, zone=2, x=5.0, y=-1.0),
                   MemberObservation(id=2), MemberObservation(id=3)]
    msg.terrain_cost = [k] * 256
    msg.terrain_seen = [1.0] * 256
    return msg


class TestRecorder(unittest.TestCase):

    def test_publish_an_episode(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_recorder')
            obs_pub = node.create_publisher(Observation, '/observation', 50)
            cmd_pub = node.create_publisher(Twist, '/cmd_vel', 10)
            odom_pub = node.create_publisher(Odometry, '/odom', 10)
            people_pub = node.create_publisher(PersonArray, '/team/ground_truth', 10)
            end = time.monotonic() + 20.0
            while obs_pub.get_subscription_count() == 0 and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertGreater(obs_pub.get_subscription_count(), 0, 'no recorder')

            people = PersonArray()
            people.header.frame_id = 'odom'
            people.people = [Person(id=0), Person(id=1)]
            people.people[1].position.x = 3.0
            odom = Odometry()
            odom.pose.pose.position.x = 7.0
            odom.pose.pose.orientation.w = 1.0
            for k in range(ROWS):
                cmd = Twist()
                cmd.linear.x = 0.5
                for publisher, msg in ((people_pub, people), (odom_pub, odom),
                                       (cmd_pub, cmd)):
                    publisher.publish(msg)
                time.sleep(0.05)  # let the recorder take them before the observation
                obs_pub.publish(observation(k))
                time.sleep(0.05)
        finally:
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestSavedEpisode(unittest.TestCase):

    def test_file(self):
        data = np.load(OUTPUT / 'test.npz')
        self.assertEqual(int(data['vector_version']), vector.VERSION)
        self.assertEqual(len(data['time']), ROWS)
        np.testing.assert_allclose(data['time'], 100 + np.arange(ROWS))
        self.assertEqual(data['vector'].shape, (ROWS, vector.length(3)))
        np.testing.assert_allclose(data['leader'][:, 1], np.arange(ROWS))
        np.testing.assert_array_equal(data['member_ids'], [1, 2, 3])
        np.testing.assert_array_equal(data['member_detected'][0], [True, False, False])
        self.assertEqual(data['terrain_cost'].shape, (ROWS, 256))
        self.assertEqual(int(data['terrain_cost'][7, 0]), 7)
        # Every row after the first few has the command, the true pose and the people.
        last = -1
        np.testing.assert_allclose(data['cmd'][last], [0.5, 0.0])
        np.testing.assert_allclose(data['robot_pose'][last], [7.0, 0, 0, 0, 0, 0])
        np.testing.assert_array_equal(data['people_ids'], [0, 1])
        self.assertEqual(data['people_xyz'].shape, (ROWS, 2, 3))
        self.assertTrue(math.isclose(data['people_xyz'][last, 1, 0], 3.0))
