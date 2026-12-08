"""A test method that drives along the trail's center line, to check the terrain in
episodes.

It is not one of the compared methods: it ignores the team and drives the robot over the
trail itself, through the safety filter (ADR 0014), for example to see how the robot
copes with the steep stretches. Pure pursuit: from the end of the warm-up, every 0.1 s
of simulated time, it steers toward the point on the trail `lookahead` m ahead of the
robot's own place on it, at a constant speed, on /cmd_vel_raw.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from offroad_msgs.msg import EpisodeStatus
from offroad_team.team import WARMUP
from offroad_team.trail import Trail
from offroad_worlds.dem import DEFAULT, DemTerrain
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


def steer(x: float, y: float, yaw: float, tx: float, ty: float, speed: float) -> float:
    """Pure pursuit: the angular velocity that takes the robot on an arc through (tx, ty)."""
    dx, dy = tx - x, ty - y
    forward = math.cos(yaw) * dx + math.sin(yaw) * dy
    left = -math.sin(yaw) * dx + math.cos(yaw) * dy
    distance2 = forward * forward + left * left
    return 0.0 if distance2 < 1e-9 else speed * 2.0 * left / distance2


class TrailNode(Node):
    def __init__(self):
        super().__init__('trail_driver')
        self.speed = self.declare_parameter('speed', 0.6).value
        self.lookahead = self.declare_parameter('lookahead', 1.5).value
        self.trail = Trail(DemTerrain(self.declare_parameter('terrain', DEFAULT).value).trail)
        self.start = None
        self.pose = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(EpisodeStatus, '/episode/status', self.on_status, latched)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.create_timer(0.1, self.on_timer)

    def on_status(self, msg: EpisodeStatus):
        if msg.status == EpisodeStatus.STATUS_RUNNING:
            self.start = msg.start_time

    def on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)

    def on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start is None or self.pose is None or now < self.start + WARMUP:
            return
        x, y, yaw = self.pose
        s, _ = self.trail.project(x, y)
        target_s = min(s + self.lookahead, self.trail.length)
        tx, ty = self.trail.point(target_s)
        cmd = Twist()
        cmd.linear.x = float(self.speed)
        cmd.angular.z = float(steer(x, y, yaw, float(tx), float(ty), self.speed))
        self.publisher.publish(cmd)


def main():
    rclpy.init()
    node = TrailNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
