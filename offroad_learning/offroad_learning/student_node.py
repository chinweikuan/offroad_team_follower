"""Policy 1 driving (ADR 0023 and 0025): the student node, method `student` in
episode.launch.py.

    /observation (offroad_msgs/Observation) -> plan (nav_msgs/Path), speed_limit
        (nav2_msgs/SpeedLimit)

For every observation it builds the input with features.py, as training did from the
recording's rows, and runs the network on the CPU: a route, 15 points in the robot's frame
from the robot along it, and a speed limit (route_labels.py). The points, joined by
straight lines every 0.05 m from the robot, go with the speed limit to a controller node
like the baseline's (offroad_control), and its command through the safety filter (ADR
0014). Nothing is done to the output after the network: standing still is the network's
own class (model.py), sent as no route and a speed limit of 0.

With a model trained on ego_frames (ADR 0028), the pose from /odom at each observation
is kept beside it, and the past frames are moved by them into the present robot frame,
as training moved the recording's by its `robot_pose`, the same latest /odom; until a
pose has come, observations are not kept.

The route is placed in odom with the latest pose from /odom, at the robot's height (the
controller transforms it into the robot's tilted frame, ADR 0018). Until the episode runs
it sends no route and a speed limit of 0. Each pose faces along its segment; RPP follows
the positions and does not turn to these (ADR 0025).

oracle:=true decides nothing: it passes on the shadow teacher's latest route
(/teacher/plan) and speed limit (/teacher/speed_limit), through the 15 points exactly as
labels and driving do. What it loses against the teacher, the points lose, and no student
can win back (the interface check, ADR 0025).

It needs PyTorch, installed in the container's /opt/ml environment (phase 0.4); the
launch runs it with that Python. The time each observation takes, from its arrival to
the route, is logged every 600 observations and at the end (p50 and p99); ADR 0022 asks
for a p99 of 10 ms at most.
"""

import math
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as PathMsg
from offroad_lockstep.participant import Participant, lockstep
from offroad_msgs.msg import EpisodeStatus, Observation
from offroad_observation import vector
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from offroad_learning import features
from offroad_learning.route_labels import (MIN_ROUTE, arc, headings, in_robot_frame,
                                           points_of, route_from, to_odom)

REPORT_EVERY = 600


class StudentNode(Node):
    def __init__(self):
        super().__init__('student')
        self.oracle = bool(self.declare_parameter('oracle', False).value)
        self.stand_threshold = float(self.declare_parameter('stand_threshold', 0.5).value)
        if self.oracle:
            self.config, self.policy = features.FeatureConfig(), None
            self.teacher_route, self.teacher_limit = None, 0.0
            self.create_subscription(PathMsg, '/teacher/plan', self.on_teacher_route, 10)
            self.create_subscription(SpeedLimit, '/teacher/speed_limit',
                                     self.on_teacher_limit, 10)
            described = "oracle: the shadow teacher's routes through 15 points"
        else:
            import torch

            from offroad_learning import model
            self.model = model
            path = self.declare_parameter('model', '').value
            if not path:
                raise ValueError('the parameter model, a checkpoint (.pt), is required')
            torch.set_num_threads(int(self.declare_parameter('threads', 1).value))
            self.policy, self.config, saved = model.load(path)
            described = (f'{path}: best epoch {saved.get("best_epoch")}, '
                         f'{model.parameter_count(self.policy):,} parameters, '
                         f'stand over {self.stand_threshold}')
        self.history = deque(maxlen=self.config.history())
        self.poses = deque(maxlen=self.config.history())   # beside history (ADR 0028)
        self.running = False
        self.pose = None
        self.height = 0.0
        self.seconds = []
        self.plan_publisher = self.create_publisher(PathMsg, 'plan', 1)
        self.limit_publisher = self.create_publisher(SpeedLimit, 'speed_limit', 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(EpisodeStatus, '/episode/status', self.on_status, latched)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Observation, '/observation', self.on_observation, 10)
        # Lockstep (ADR 0024): the decision on the coordinator's 'decide' tick, from the
        # step's observation and odometry; without it, on each observation on arrival.
        self.lockstep = Participant(self) if lockstep(self) else None
        self.latest = None
        if self.lockstep:
            self.lockstep.needs_odometry()  # its step's, before a stage
            self.lockstep.on('decide', self.on_decide)
            self.lockstep.output(self.plan_publisher, self.limit_publisher)
            self.lockstep.start()
        self.get_logger().info(described)

    def on_status(self, msg: EpisodeStatus):
        running = msg.status == EpisodeStatus.STATUS_RUNNING
        if running and not self.running:
            self.history.clear()     # the frames start with the episode
            self.poses.clear()
        self.running = running

    def on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose, self.height = (p.x, p.y, yaw), p.z
        if self.lockstep:
            self.lockstep.saw_odometry(msg.header.stamp)

    def on_teacher_route(self, msg: PathMsg):
        self.teacher_route = np.array([(p.pose.position.x, p.pose.position.y)
                                       for p in msg.poses]).reshape(-1, 2)

    def on_teacher_limit(self, msg: SpeedLimit):
        self.teacher_limit = float(msg.speed_limit)

    def decide(self, points: np.ndarray) -> tuple[np.ndarray, float] | None:
        """(the route's 15 points in the robot's frame, the speed limit) of this
        observation, a speed limit of 0 to stand; None for no decision yet."""
        if self.oracle:
            route = self.teacher_route
            if route is None:
                return None
            if len(route) < 2 or arc(route)[-1] < MIN_ROUTE or self.teacher_limit <= 0.0:
                return np.zeros((0, 2)), 0.0
            return points_of(in_robot_frame(route, self.pose)), self.teacher_limit
        vec, grid = features.features(np.asarray(self.history), points, self.config,
                                      np.asarray(self.poses))
        route_points, speed, _ = self.model.act(self.policy, grid, vec, self.stand_threshold)
        return route_points, speed

    def on_observation(self, msg: Observation):
        if self.lockstep:
            self.latest = msg
        else:
            self.act(msg)

    def on_decide(self):
        if self.latest is not None:
            self.act(self.latest)
            self.latest = None

    def act(self, msg: Observation):
        t0 = time.perf_counter()
        route, speed = np.zeros((0, 2)), 0.0
        if self.running and (self.pose is not None or not self.config.ego_frames):
            self.history.append(vector.from_message(msg))
            self.poses.append(self.pose if self.pose is not None else (math.nan,) * 3)
            points = np.stack([msg.leader_path_x, msg.leader_path_y], axis=-1) \
                if len(msg.leader_path_x) else np.zeros((0, 2))
            if len(points) >= 2 and self.pose is not None:
                decided = self.decide(points)
                if decided is not None and decided[1] > 0.0 and len(decided[0]):
                    route = to_odom(route_from(decided[0]), self.pose)
                    speed = decided[1]
        self.publish(route, speed)
        if self.running:
            self.seconds.append(time.perf_counter() - t0)
            if len(self.seconds) % REPORT_EVERY == 0:
                self.report()

    def publish(self, route: np.ndarray, speed: float):
        """As the rule program's node: the limit first, then the route (n, 2) in odom at
        the robot's height; no route and a limit of 0 to stand still."""
        stamp = self.get_clock().now().to_msg()
        path = PathMsg()
        path.header.stamp, path.header.frame_id = stamp, 'odom'
        for (x, y), yaw in zip(route, headings(route)):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.position.z = float(self.height)
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(pose)
        limit = SpeedLimit()
        limit.header = path.header
        limit.percentage = False
        limit.speed_limit = float(speed) if len(route) else 0.0
        self.limit_publisher.publish(limit)
        self.plan_publisher.publish(path)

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
