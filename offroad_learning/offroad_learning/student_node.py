"""Policy 1 driving (ADR 0022): the student node, method `student` in episode.launch.py.

    /observation (offroad_msgs/Observation) -> /cmd_vel_raw (geometry_msgs/Twist)

For every observation it builds the input with features.py from the observations it has
received, as training did from the recording's rows, runs the network on the CPU and
publishes the command, through the safety filter (ADR 0014). Until the episode runs it
sends zero: its frames and the leader's path start with the episode, as in the data.

A linear command slower than `stop_below` (default 0.05 m/s, 0 for none) is sent as 0,
the angular command unchanged. The network learns the teacher's stops, whose label is
exactly 0, but a regression's output is near 0, not 0: in phase 3's round 2 it asked for
a median 0.01 to 0.02 m/s while the leader stood, and the robot crept on, often too fast
to count as stopped (0.05 m/s, offroad_metrics) and into people. This is a step after
the network, not learned; ADR 0022. A network with the stop head (model.py) also sends
linear 0 when its probability of stopping is over `stop_threshold` (default 0.5).

It needs PyTorch, installed in the container's /opt/ml environment (phase 0.4); the
launch runs it with that Python. The time each observation takes, from its arrival to
the command, is logged every 600 observations and at the end (p50 and p99); ADR 0022
asks for a p99 of 10 ms at most.
"""

import time
from collections import deque

import numpy as np
import rclpy
import torch
from geometry_msgs.msg import Twist
from offroad_msgs.msg import EpisodeStatus, Observation
from offroad_observation import vector
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from offroad_learning import features, model

REPORT_EVERY = 600


def deadband(command, stop_below: float):
    """(linear, angular) with a linear command slower than stop_below set to 0."""
    linear, angular = command
    return (0.0 if abs(linear) < stop_below else linear), angular


class StudentNode(Node):
    def __init__(self):
        super().__init__('student')
        path = self.declare_parameter('model', '').value
        if not path:
            raise ValueError('the parameter model, a checkpoint (.pt), is required')
        torch.set_num_threads(int(self.declare_parameter('threads', 1).value))
        self.stop_below = float(self.declare_parameter('stop_below', 0.05).value)
        self.stop_threshold = float(self.declare_parameter('stop_threshold', 0.5).value)
        self.policy, self.config, saved = model.load(path)
        self.history = deque(maxlen=self.config.history())
        self.running = False
        self.seconds = []
        self.publisher = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(EpisodeStatus, '/episode/status', self.on_status, latched)
        self.create_subscription(Observation, '/observation', self.on_observation, 10)
        self.get_logger().info(f'{path}: best epoch {saved.get("best_epoch")}, '
                               f'{model.parameter_count(self.policy):,} parameters, '
                               f'stop below {self.stop_below} m/s'
                               + (f', stop head over {self.stop_threshold}'
                                  if self.policy.stop_head else ''))

    def on_status(self, msg: EpisodeStatus):
        running = msg.status == EpisodeStatus.STATUS_RUNNING
        if running and not self.running:
            self.history.clear()     # the frames start with the episode
        self.running = running

    def on_observation(self, msg: Observation):
        t0 = time.perf_counter()
        twist = Twist()
        if self.running:
            self.history.append(vector.from_message(msg))
            path = np.stack([msg.leader_path_x, msg.leader_path_y], axis=-1) \
                if len(msg.leader_path_x) else np.zeros((0, 2))
            if len(path) >= 2:
                vec, grid = features.features(np.asarray(self.history), path, self.config)
                linear, angular = deadband(
                    model.act(self.policy, grid, vec, self.stop_threshold), self.stop_below)
                twist.linear.x, twist.angular.z = float(linear), float(angular)
        self.publisher.publish(twist)
        if self.running:
            self.seconds.append(time.perf_counter() - t0)
            if len(self.seconds) % REPORT_EVERY == 0:
                self.report()

    def report(self):
        if self.seconds:
            ms = 1000 * np.asarray(self.seconds)
            self.get_logger().info(f'{len(ms)} observations: p50 '
                                   f'{np.percentile(ms, 50):.2f} ms, p99 '
                                   f'{np.percentile(ms, 99):.2f} ms')


def main():
    rclpy.init()
    node = StudentNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.report()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
