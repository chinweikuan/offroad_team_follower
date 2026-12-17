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
from grid_map_msgs.msg import GridMap
from launch import LaunchDescription
from launch_ros.actions import Node
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from offroad_msgs.msg import (
    EpisodeStatus, MemberObservation, Observation, Person, PersonArray, SafetyFilter,
    TeamEvent,
)
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time

from offroad_observation import vector

OUTPUT = Path(tempfile.mkdtemp(prefix='offroad_recorder_test_'))
ROWS = 20
MAP_STAMPS = []  # the terrain maps' stamps, as published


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
    if k >= 3:  # the path from the episode's start: k points along x
        msg.leader_path_x = [float(i) for i in range(k)]
        msg.leader_path_y = [0.5] * k
    return msg


class TestRecorder(unittest.TestCase):

    def test_publish_an_episode(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_recorder')
            obs_pub = node.create_publisher(Observation, '/observation', 50)
            cmd_pub = node.create_publisher(Twist, '/cmd_vel', 10)
            teacher_pub = node.create_publisher(Twist, '/teacher/cmd_vel', 10)
            filter_pub = node.create_publisher(SafetyFilter, '/safety/filter', 10)
            limit_pub = node.create_publisher(SpeedLimit, '/speed_limit', 10)
            odom_pub = node.create_publisher(Odometry, '/odom', 10)
            people_pub = node.create_publisher(PersonArray, '/team/ground_truth', 10)
            map_pub = node.create_publisher(GridMap, '/terrain/grid_map', 10)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            status_pub = node.create_publisher(EpisodeStatus, '/episode/status', latched)
            event_pub = node.create_publisher(TeamEvent, '/team/event', latched)
            end = time.monotonic() + 20.0
            while obs_pub.get_subscription_count() == 0 and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertGreater(obs_pub.get_subscription_count(), 0, 'no recorder')

            people = PersonArray()
            people.header.frame_id = 'odom'
            people.people = [Person(id=0, state=Person.STATE_STOPPED),
                             Person(id=1, state=Person.STATE_RESTING)]
            people.people[1].position.x = 3.0
            # Published once, early, as the monitor and the team do; latched.
            event_pub.publish(TeamEvent(scenario='S6', seed=100_003,
                                        status=TeamEvent.STATUS_ACTIVE, start_time=70.5,
                                        person_ids=[1]))
            status_pub.publish(EpisodeStatus(status=EpisodeStatus.STATUS_RUNNING,
                                             start_time=101.0))
            odom = Odometry()
            odom.pose.pose.position.x = 7.0
            odom.pose.pose.orientation.w = 1.0
            for k in range(ROWS):
                cmd = Twist()
                cmd.linear.x = 0.5
                # The method asked for 0.8 m/s; the filter slowed it for terrain.
                filtered = SafetyFilter(raw_linear=0.8, linear=0.5,
                                        cause=SafetyFilter.CAUSE_TERRAIN)
                # The teacher in shadow mode would have turned.
                teacher = Twist()
                teacher.linear.x, teacher.angular.z = 0.4, 0.3
                if k >= 2:  # a terrain map from a point cloud 0.3 s old
                    terrain = GridMap()
                    terrain.header.stamp = Time(
                        nanoseconds=node.get_clock().now().nanoseconds - 300_000_000).to_msg()
                    map_pub.publish(terrain)
                    MAP_STAMPS.append(terrain.header.stamp.sec
                                      + terrain.header.stamp.nanosec * 1e-9)
                for publisher, msg in ((people_pub, people), (odom_pub, odom),
                                       (cmd_pub, cmd), (filter_pub, filtered),
                                       (teacher_pub, teacher),
                                       (limit_pub, SpeedLimit(speed_limit=0.6))):
                    publisher.publish(msg)
                time.sleep(0.05)  # let the recorder take them before the observation
                obs_pub.publish(observation(k))
                time.sleep(0.05)
            status_pub.publish(EpisodeStatus(
                status=EpisodeStatus.STATUS_ENDED, start_time=101.0,
                end=EpisodeStatus.END_STUCK, failure=True, detail='stuck'))
            time.sleep(0.5)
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
        # The leader's path, padded with NaN; empty before the episode.
        self.assertEqual(data['leader_path'].shape, (ROWS, 64, 2))
        np.testing.assert_array_equal(data['leader_path_length'],
                                      [0, 0, 0, *range(3, ROWS)])
        self.assertTrue(np.isnan(data['leader_path'][0]).all())
        np.testing.assert_allclose(data['leader_path'][7, :7, 0], np.arange(7))
        np.testing.assert_allclose(data['leader_path'][7, :7, 1], 0.5)
        self.assertTrue(np.isnan(data['leader_path'][7, 7:]).all())
        # Every row after the first few has the command, the true pose and the people.
        last = -1
        np.testing.assert_allclose(data['cmd'][last], [0.5, 0.0])
        np.testing.assert_allclose(data['cmd_raw'][last], [0.8, 0.0], rtol=1e-6)
        self.assertEqual(int(data['filter_cause'][last]), SafetyFilter.CAUSE_TERRAIN)
        self.assertAlmostEqual(float(data['speed_limit'][last]), 0.6)
        np.testing.assert_allclose(data['teacher_cmd'][last], [0.4, 0.3])
        np.testing.assert_allclose(data['robot_pose'][last], [7.0, 0, 0, 0, 0, 0])
        np.testing.assert_array_equal(data['people_ids'], [0, 1])
        self.assertEqual(data['people_xyz'].shape, (ROWS, 2, 3))
        self.assertTrue(math.isclose(data['people_xyz'][last, 1, 0], 3.0))
        np.testing.assert_array_equal(data['people_state'][last],
                                      [Person.STATE_STOPPED, Person.STATE_RESTING])
        # The terrain maps: each one's stamp and arrival, 0.3 s apart (ADR 0024); each
        # row has the latest one's stamp, NaN before the first.
        np.testing.assert_allclose(data['terrain_map_stamps'], MAP_STAMPS)
        latency = data['terrain_map_received'] - data['terrain_map_stamps']
        self.assertTrue(((latency > 0.29) & (latency < 1.0)).all(), latency)
        self.assertTrue(np.isnan(data['terrain_map_time'][:2]).all())
        self.assertAlmostEqual(float(data['terrain_map_time'][last]), MAP_STAMPS[-1])
        # The episode and its event.
        self.assertEqual(float(data['episode_start']), 101.0)
        self.assertEqual(int(data['end']), EpisodeStatus.END_STUCK)
        self.assertTrue(bool(data['failure']))
        self.assertEqual(str(data['end_detail']), 'stuck')
        self.assertEqual((str(data['scenario']), int(data['seed'])), ('S6', 100_003))
        self.assertEqual(int(data['event_status']), TeamEvent.STATUS_ACTIVE)
        self.assertEqual(float(data['event_start_time']), 70.5)
        np.testing.assert_array_equal(data['event_person_ids'], [1])
        self.assertEqual(list(OUTPUT.glob('*.partial.npz')), [])
