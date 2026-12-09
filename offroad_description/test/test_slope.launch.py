"""The robot must hold still on a 40 degree slope, facing up, down and across it.

Go2 is rated for 40 degree slopes. The first stand-in, with frictionless balls, slid away
across 10 and 25 degree slopes (ADR 0003). The four-wheel stand-in with its center of
mass 0.38 m high tipped over backwards facing up a 30 degree slope and slid from about
32 degrees in every direction; its center of mass is now 0.22 m high (ADR 0016).

Three robots stand on the same plane, 5 m apart, placed parallel to the ground as
offroad_worlds.spawn_pose.aligned_pose does (ADR 0005). Odometry cannot show a slide (the
wheels do not turn), so the test reads the models' true poses from Gazebo.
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
from gz.transport13 import Node
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node as RosNode
from launch_ros.substitutions import FindPackageShare

WORLD = Path(__file__).resolve().parent / 'worlds' / 'slope_40.sdf'
SLOPE = math.radians(40.0)  # the plane falls toward +x
# Name: (y, yaw). Facing up the slope is facing -x.
ROBOTS = {'go2_uphill': (-5.0, math.pi), 'go2_downhill': (0.0, 0.0),
          'go2_across': (5.0, math.pi / 2)}
MARGIN = 0.02  # m between the wheels and the ground at the start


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
    spawns = []
    for name, (y, yaw) in ROBOTS.items():
        z, roll, pitch = aligned(yaw)
        spawns.append(RosNode(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-file', str(urdf), '-name', name, '-x', '0.0', '-y', str(y),
                       '-z', str(z), '-R', str(roll), '-P', str(pitch), '-Y', str(yaw)]))
    return LaunchDescription([
        gz,
        TimerAction(period=5.0, actions=spawns),
        launch_testing.actions.ReadyToTest(),
    ])


class TestHoldOnSlope(unittest.TestCase):

    def setUp(self):
        self.lock = threading.Lock()
        self.poses = {}  # name: (sim time, x, y, z, tilt in degrees)
        self.node = Node()
        self.node.subscribe(Pose_V, '/world/slope/pose/info', self.on_pose)

    def on_pose(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name in ROBOTS:
                q = p.orientation
                up_z = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)  # the body's z axis, vertical part
                with self.lock:
                    self.poses[p.name] = (stamp, p.position.x, p.position.y, p.position.z,
                                          math.degrees(math.acos(max(-1.0, min(1.0, up_z)))))

    def poses_at_sim_time(self, target, timeout=120.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                if len(self.poses) == len(ROBOTS) and all(
                        p[0] >= target for p in self.poses.values()):
                    return dict(self.poses)
            time.sleep(0.05)
        self.fail(f'no pose of every robot at sim time {target} s')

    def test_holds_still_facing_up_down_and_across(self):
        spawned = self.poses_at_sim_time(0.0)
        start = max(p[0] for p in spawned.values())
        # Let them settle for 5 s of simulated time, then watch for 10 s.
        settled = self.poses_at_sim_time(start + 5.0)
        later = self.poses_at_sim_time(start + 15.0)
        for name in ROBOTS:
            with self.subTest(name):
                moved = math.dist(settled[name][1:4], later[name][1:4])
                self.assertLess(moved, 0.05, f'{name} slid {moved:.3f} m in 10 s')
                # Standing on the plane, the body tilts as much as the slope.
                self.assertAlmostEqual(later[name][4], 40.0, delta=2.0,
                                       msg=f'{name} tilts {later[name][4]:.1f} degrees')
