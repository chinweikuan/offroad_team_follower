"""The shared safety filter (ADR 0014) between every method and the robot.

Inputs:
    /cmd_vel_raw                       the method's command (geometry_msgs/Twist)
    /odom                              the robot's true pose (ADR 0006)
    /observation_costmap/costmap_raw   the terrain-only costmap (ADR 0010)
    /team/detections                   the people the robot detects (ADR 0009)

Each command is filtered when it arrives (safety_filter.py) and published on /cmd_vel,
with the command before and after and the cause on /safety/filter. Zero is sent instead
while any input has not arrived yet, and, every `period` of simulated time, when no
command has come for `timeout`: Gazebo's drive keeps the last command it received, so a
method that stops publishing would otherwise leave the robot driving.
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
from offroad_lockstep.participant import Participant, lockstep
from offroad_msgs.msg import PersonDetection, PersonDetectionArray, SafetyFilter
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from offroad_safety import safety_filter as sf


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def grid_from_message(msg: Costmap) -> sf.CostGrid:
    meta = msg.metadata
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(meta.size_y, meta.size_x)
    return sf.CostGrid(data, meta.origin.position.x, meta.origin.position.y, meta.resolution)


class FilterNode(Node):
    def __init__(self):
        super().__init__('safety_filter')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.world_frame = param('world_frame', 'odom')
        self.timeout = param('timeout', 0.5)
        period = param('period', 0.1)
        if period <= 0.0 or self.timeout <= 0.0:
            raise ValueError('period and timeout must be positive')
        self.filter = sf.SafetyFilter(
            horizon=param('horizon', sf.HORIZON), step=param('step', sf.STEP),
            person_gap=param('person_gap', sf.PERSON_GAP),
            closing_speed=param('closing_speed', sf.CLOSING_SPEED),
            cause_radius=param('cause_radius', sf.CAUSE_RADIUS),
            speed_step=param('speed_step', sf.SPEED_STEP),
            half_length=param('half_length', sf.HALF_LENGTH),
            half_width=param('half_width', sf.HALF_WIDTH),
            person_radius=param('person_radius', sf.PERSON_RADIUS))

        self.received = None  # s, when the latest command arrived
        self.pose = None
        self.grid = None
        self.detections = None
        self.create_subscription(Twist, '/cmd_vel_raw', self.on_command, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Costmap, '/observation_costmap/costmap_raw', self.on_costmap, 1)
        self.create_subscription(
            PersonDetectionArray, '/team/detections', self.on_detections, 10)
        self.cmd_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_publisher = self.create_publisher(SafetyFilter, '/safety/filter', 10)
        # Lockstep (ADR 0024): the command waits for the coordinator's 'filter' tick, so
        # that the filter works at the step's time (its own clock may not have reached it
        # when the command arrives); the controller sends one every step, so there is no
        # watchdog.
        self.lockstep = Participant(self) if lockstep(self) else None
        if self.lockstep:
            self.lockstep.needs_odometry()  # its step's, before a stage
        self.command = None
        if self.lockstep:
            self.lockstep.on('filter', self.on_filter_tick)
            self.lockstep.output(self.cmd_publisher, self.status_publisher)
            self.lockstep.start()
        else:
            self.create_timer(period, self.on_timer)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_command(self, msg: Twist):
        if self.lockstep:
            self.command = msg
        else:
            self.filter_command(msg)

    def on_filter_tick(self):
        if self.command is not None:
            self.filter_command(self.command)
            self.command = None

    def filter_command(self, msg: Twist):
        self.received = self.now()
        v, w = msg.linear.x, msg.angular.z
        status = self.status()
        status.raw_linear, status.raw_angular = float(v), float(w)
        if self.pose is None or self.grid is None or self.detections is None:
            status.cause = SafetyFilter.CAUSE_NOT_READY
            self.get_logger().info('waiting for the pose, the costmap and the detections',
                                   throttle_duration_sec=5.0)
        else:
            result = self.filter(v, w, self.pose, self.grid, self.people())
            status.linear, status.angular = float(result.linear), float(result.angular)
            status.cause = int(result.cause)
        self.publish(status)

    def on_timer(self):
        """The watchdog."""
        if self.received is None or self.now() - self.received > self.timeout:
            status = self.status()
            status.raw_linear = status.raw_angular = math.nan
            status.cause = SafetyFilter.CAUSE_NO_COMMAND
            self.publish(status)

    def status(self) -> SafetyFilter:
        status = SafetyFilter()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = self.world_frame
        return status

    def publish(self, status: SafetyFilter):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(status.linear), float(status.angular)
        self.cmd_publisher.publish(cmd)
        self.status_publisher.publish(status)

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.lockstep:
            self.lockstep.saw_odometry(msg.header.stamp)

    def on_costmap(self, msg: Costmap):
        if msg.header.frame_id != self.world_frame:
            self.get_logger().warn(
                f'costmap in frame {msg.header.frame_id}, expected {self.world_frame}',
                throttle_duration_sec=5.0)
            return
        self.grid = grid_from_message(msg)

    def on_detections(self, msg: PersonDetectionArray):
        self.detections = list(msg.detections)

    def people(self) -> list[sf.Detection]:
        """The detections, relative to the robot, placed at its current pose."""
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        return [sf.Detection(x + c * d.x - s * d.y, y + s * d.x + c * d.y,
                             d.zone == PersonDetection.ZONE_NEAR) for d in self.detections]


def main():
    rclpy.init()
    node = FilterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
