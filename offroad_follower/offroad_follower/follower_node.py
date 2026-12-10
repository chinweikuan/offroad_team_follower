"""The rule program as a ROS node (ADR 0018).

Every 0.1 s of simulated time from the end of the warm-up, it builds a View, runs the
rule program, and publishes the route to the target (nav_msgs/Path on `plan`) and the
speed limit (nav2_msgs/SpeedLimit on `speed_limit`) for the controller node
(offroad_control), and the plan's reasons (std_msgs/String on `reasons`).

The route lies at the robot's own height. Nav2's controllers transform it into the
robot's frame, which tilts with the slope; a route at height 0 with the robot 5.6 m lower
and rolled 9.5 degrees came out up to meters off, the carrot behind the robot, and RPP
backed up the whole episode.

Inputs, for now (phase 2.c), the interim ones of the controller's trial: the trail, and
everyone's true position and script state from /team/ground_truth, with velocities
differenced from the positions. Phases 2.d and 2.e give the baseline and the teacher
their own (ADR 0018).
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as PathMsg
from offroad_msgs.msg import EpisodeStatus, PersonArray
from offroad_team.team import LEADER_ID, WARMUP, State
from offroad_team.trail import Trail
from offroad_worlds.dem import DEFAULT, DemTerrain
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from offroad_follower.route import route
from offroad_follower.rules import RuleProgram
from offroad_follower.tracks import Tracks
from offroad_follower.view import PersonView, View

PERIOD = 0.1  # s of simulated time


class FollowerNode(Node):
    def __init__(self):
        super().__init__('follower')
        terrain = self.declare_parameter('terrain', DEFAULT).value
        self.trail = Trail(DemTerrain(terrain).trail)
        self.program = RuleProgram()
        self.tracks = Tracks()
        self.start = None
        self.pose = None
        self.height = 0.0
        self.people = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(EpisodeStatus, '/episode/status', self.on_status, latched)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(PersonArray, '/team/ground_truth', self.on_people, 10)
        self.plan_publisher = self.create_publisher(PathMsg, 'plan', 1)
        self.limit_publisher = self.create_publisher(SpeedLimit, 'speed_limit', 1)
        self.reasons_publisher = self.create_publisher(String, 'reasons', 10)
        self.create_timer(PERIOD, self.on_timer)
        self._last_reasons = None

    def on_status(self, msg: EpisodeStatus):
        if msg.status == EpisodeStatus.STATUS_RUNNING:
            self.start = msg.start_time

    def on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        self.height = p.z

    def on_people(self, msg: PersonArray):
        self.people = msg.people

    def on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start is None or self.pose is None or not self.people:
            return
        self.tracks.update(now, {p.id: (p.position.x, p.position.y) for p in self.people})
        if now < self.start + WARMUP:
            return
        people = {p.id: PersonView(p.id, p.position.x, p.position.y,
                                   *self.tracks.velocity(p.id), State(p.state))
                  for p in self.people}
        view = View(now, self.pose, self.trail, people[LEADER_ID],
                    tuple(v for pid, v in sorted(people.items()) if pid != LEADER_ID))
        plan = self.program.step(view)
        robot_s, robot_d = self.trail.project(self.pose[0], self.pose[1])
        self.publish(route(self.trail, plan, robot_s, robot_d), plan.speed)
        reasons = '; '.join(plan.reasons)
        if reasons != self._last_reasons:
            self.reasons_publisher.publish(String(data=f'{now:.1f} {reasons}'))
            self._last_reasons = reasons

    def publish(self, poses, speed: float):
        stamp = self.get_clock().now().to_msg()
        path = PathMsg()
        path.header.stamp, path.header.frame_id = stamp, 'odom'
        for x, y, yaw in poses:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            # At the robot's height: the controller transforms the route into the robot's
            # tilted frame, and a route at another height would shift forward or back.
            pose.pose.position.z = float(self.height)
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(pose)
        limit = SpeedLimit()
        limit.header = path.header
        limit.percentage = False
        limit.speed_limit = float(speed) if len(poses) else 0.0
        # The limit first: a route never arrives with the limit of the step before.
        self.limit_publisher.publish(limit)
        self.plan_publisher.publish(path)


def main():
    rclpy.init()
    node = FollowerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
