"""The robot must turn as commanded across a 20 degree slope (ADR 0020).

With skid steering the stand-in turned at 55 to 70 % of the command on flat ground, and
on slopes of 10 degrees and more it locked facing up or down the slope, one side's
wheels slipping. Four-wheel steering turns at the command on slopes up to 30 degrees.

The robot stands across the slope, parallel to it (as offroad_worlds.spawn_pose does,
ADR 0005), turns in place at 0.8 rad/s on /cmd_vel and then drives at 0.4 m/s while
turning at 0.4 rad/s, through a half turn or more each, so that it faces up and down
the slope on the way. Its true pose comes from Gazebo.
"""

import math
import tempfile
import threading
import time
import unittest
from pathlib import Path

import launch_testing
import pytest
import xacro
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node as RosNode
from launch_ros.substitutions import FindPackageShare

WORLD = Path(__file__).resolve().parent / 'worlds' / 'slope_20.sdf'
SLOPE = math.radians(20.0)  # the plane falls toward +x
YAW = math.pi / 2  # across the slope
MARGIN = 0.02  # m between the wheels and the ground at the start
NAME = 'go2_turning'


def aligned(yaw: float) -> tuple[float, float, float]:
    """(z, roll, pitch) at x = 0: parallel to the plane, wheels MARGIN above it."""
    k = math.tan(SLOPE)
    b, d = -k * math.cos(yaw), k * math.sin(yaw)  # ground rise along the robot's x and y
    return MARGIN, math.asin(d / math.sqrt(1.0 + b * b + d * d)), -math.atan(b)


@pytest.mark.launch_test
def generate_test_description():
    urdf = Path(tempfile.mkdtemp()) / 'go2.urdf'
    share = Path(FindPackageShare('offroad_description').find('offroad_description'))
    urdf.write_text(xacro.process_file(str(share / 'urdf' / 'go2_sim.urdf.xacro')).toxml())
    gz = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', str(WORLD)], output='screen')
    z, roll, pitch = aligned(YAW)
    spawn = RosNode(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-file', str(urdf), '-name', NAME, '-x', '0.0', '-y', '0.0',
                   '-z', str(z), '-R', str(roll), '-P', str(pitch), '-Y', str(YAW)])
    return LaunchDescription([
        gz,
        TimerAction(period=5.0, actions=[spawn]),
        launch_testing.actions.ReadyToTest(),
    ])


def turn_about_body_z(q0, q1) -> float:
    """The rotation from q0 to q1 (w, x, y, z) about the body's z axis, for small steps."""
    w0, x0, y0, z0 = q0
    w1, x1, y1, z1 = q1
    # conj(q0) * q1
    w = w0 * w1 + x0 * x1 + y0 * y1 + z0 * z1
    z = w0 * z1 - x0 * y1 + y0 * x1 - z0 * w1
    if w < 0.0:  # q and -q are the same rotation
        w, z = -w, -z
    return 2.0 * math.atan2(z, w)


class TestTurnOnSlope(unittest.TestCase):

    def setUp(self):
        self.lock = threading.Lock()
        self.poses = []  # (sim time, w, x, y, z)
        self.node = Node()
        self.node.subscribe(Pose_V, '/world/slope/pose/info', self.on_pose)
        self.publisher = self.node.advertise('/cmd_vel', Twist)

    def on_pose(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name == NAME:
                o = p.orientation
                with self.lock:
                    self.poses.append((stamp, o.w, o.x, o.y, o.z))

    def sim_time(self, timeout=120.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                if self.poses:
                    return self.poses[-1][0]
            time.sleep(0.05)
        self.fail('no pose of the robot')

    def drive(self, speed, turn, duration):
        """Commands (speed, turn) for duration s of simulated time; the achieved turn
        rate over its second half."""
        command = Twist()
        command.linear.x, command.angular.z = speed, turn
        start = self.sim_time()
        while self.sim_time() < start + duration:
            self.publisher.publish(command)
            time.sleep(0.02)
        with self.lock:
            rows = [r for r in self.poses if start + duration / 2 <= r[0] <= start + duration]
        turned = sum(turn_about_body_z(a[1:], b[1:]) for a, b in zip(rows, rows[1:]))
        return turned / (rows[-1][0] - rows[0][0])

    def test_turns_as_commanded_across_the_slope(self):
        start = self.sim_time()
        while self.sim_time() < start + 3.0:  # settle
            time.sleep(0.05)
        in_place = self.drive(0.0, 0.8, 8.0)
        driving = self.drive(0.4, 0.4, 16.0)
        self.publisher.publish(Twist())
        self.assertGreater(in_place, 0.9 * 0.8, f'turned at {in_place:.2f} rad/s in place')
        self.assertGreater(driving, 0.9 * 0.4, f'turned at {driving:.2f} rad/s driving')
