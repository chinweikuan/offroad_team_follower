"""The safety filter node without a simulator: the test drives /clock and the inputs.

A command before the inputs arrive is stopped; then it passes unchanged on free ground,
is slowed for a step ahead and stopped for a person ahead; and once commands stop
coming, the watchdog sends zero.
"""

import math
import time
import unittest

import launch_testing
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch_ros.actions import Node
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
from offroad_msgs.msg import PersonDetection, PersonDetectionArray, SafetyFilter
from rosgraph_msgs.msg import Clock

DT = 0.05  # s of simulated time per clock message


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        Node(package='offroad_safety', executable='safety_filter',
             parameters=[{'use_sim_time': True}]),
        launch_testing.actions.ReadyToTest(),
    ])


def clock(t):
    msg = Clock()
    msg.clock.sec, msg.clock.nanosec = int(t), int(round((t % 1) * 1e9))
    return msg


def costmap(wall_x=None) -> Costmap:
    """12 m at 0.15 m around the origin; lethal across the path from wall_x on."""
    n, resolution = 80, 0.15
    data = np.zeros((n, n), dtype=np.uint8)
    if wall_x is not None:
        col = int(math.floor((wall_x + 6.0) / resolution))
        data[:, col:col + 2] = 254
    msg = Costmap()
    msg.header.frame_id = 'odom'
    msg.metadata.size_x = msg.metadata.size_y = n
    msg.metadata.resolution = resolution
    msg.metadata.origin.position.x = msg.metadata.origin.position.y = -6.0
    msg.data = data.reshape(-1).tolist()
    return msg


def detections(*xs) -> PersonDetectionArray:
    msg = PersonDetectionArray()
    msg.detections = [PersonDetection(id=i + 1, zone=PersonDetection.ZONE_NEAR, x=x, y=0.0)
                      for i, x in enumerate(xs)]
    return msg


class TestFilterNode(unittest.TestCase):

    def test_filter_node(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_safety_filter')
            pubs = {name: node.create_publisher(kind, name, 10) for name, kind in [
                ('/clock', Clock), ('/odom', Odometry), ('/cmd_vel_raw', Twist),
                ('/observation_costmap/costmap_raw', Costmap),
                ('/team/detections', PersonDetectionArray)]}
            statuses, cmds = [], []
            node.create_subscription(SafetyFilter, '/safety/filter', statuses.append, 50)
            node.create_subscription(Twist, '/cmd_vel', cmds.append, 50)
            deadline = time.monotonic() + 30.0
            while node.count_subscribers('/cmd_vel_raw') == 0 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)

            odom = Odometry()
            odom.header.frame_id = 'odom'
            odom.pose.pose.orientation.w = 1.0
            forward = Twist()
            forward.linear.x, forward.angular.z = 1.0, 0.0
            t = 100.0

            def run(seconds, inputs=None, command=True):
                """Publish for some simulated time and return the statuses received."""
                nonlocal t
                first = len(statuses)
                end = t + seconds
                while t < end:
                    pubs['/clock'].publish(clock(t))
                    if inputs is not None:
                        pubs['/odom'].publish(odom)
                        pubs['/observation_costmap/costmap_raw'].publish(inputs[0])
                        pubs['/team/detections'].publish(inputs[1])
                    if command:
                        pubs['/cmd_vel_raw'].publish(forward)
                    for _ in range(4):
                        rclpy.spin_once(node, timeout_sec=0.01)
                    t = round(t + DT, 6)
                for _ in range(10):
                    rclpy.spin_once(node, timeout_sec=0.02)
                return statuses[first:]

            not_ready = run(1.0)
            free = run(1.0, (costmap(), detections()))
            # The wall's cells start at x = 0.9 m, 0.55 m ahead of the footprint.
            step = run(1.0, (costmap(wall_x=0.95), detections()))
            # A person 0.3 m ahead of the footprint, body to body.
            person = run(1.0, (costmap(), detections(0.35 + 0.25 + 0.3)))
            watchdog = run(2.0, (costmap(), detections()), command=False)
        finally:
            rclpy.shutdown()

        def last(batch):
            self.assertTrue(batch)
            return batch[-1]

        s = last(not_ready)
        self.assertEqual(s.cause, SafetyFilter.CAUSE_NOT_READY)
        self.assertEqual((s.raw_linear, s.linear), (1.0, 0.0))
        s = last(free)
        self.assertEqual((s.cause, s.linear), (SafetyFilter.CAUSE_NONE, 1.0))
        s = last(step)
        self.assertEqual(s.cause, SafetyFilter.CAUSE_TERRAIN)
        self.assertAlmostEqual(s.linear, 0.5, places=5)
        s = last(person)
        self.assertEqual((s.cause, s.linear), (SafetyFilter.CAUSE_PEOPLE, 0.0))
        s = last(watchdog)
        self.assertEqual((s.cause, s.linear, s.angular), (SafetyFilter.CAUSE_NO_COMMAND, 0, 0))
        self.assertTrue(math.isnan(s.raw_linear))
        self.assertEqual(cmds[-1].linear.x, 0.0)
        # The watchdog stops the robot within the timeout and a period of it after the
        # last command.
        at, before = watchdog[0].header.stamp, person[-1].header.stamp
        gap = (at.sec - before.sec) + (at.nanosec - before.nanosec) * 1e-9
        self.assertGreater(gap, 0.5)
        self.assertLessEqual(gap, 0.5 + 0.1 + DT + 1e-6)
