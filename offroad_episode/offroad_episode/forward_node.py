"""A test method that drives straight ahead, to check the safety filter in episodes.

It is not one of the compared methods: it gives the filter (ADR 0014) something to stop.
From the end of the warm-up it publishes a constant command on /cmd_vel_raw every 0.1 s of
simulated time; before, nothing, so the filter keeps the robot still.
"""

import rclpy
from geometry_msgs.msg import Twist
from offroad_msgs.msg import EpisodeStatus
from offroad_team.team import WARMUP
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


class ForwardNode(Node):
    def __init__(self):
        super().__init__('forward')
        self.speed = self.declare_parameter('speed', 0.5).value
        self.start = None  # s of simulated time when the episode started
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(EpisodeStatus, '/episode/status', self.on_status, latched)
        self.publisher = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.create_timer(0.1, self.on_timer)

    def on_status(self, msg: EpisodeStatus):
        if msg.status == EpisodeStatus.STATUS_RUNNING:
            self.start = msg.start_time

    def on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start is not None and now >= self.start + WARMUP:
            cmd = Twist()
            cmd.linear.x = float(self.speed)
            self.publisher.publish(cmd)


def main():
    rclpy.init()
    node = ForwardNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
