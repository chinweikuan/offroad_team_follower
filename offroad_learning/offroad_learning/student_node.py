"""Policy 1 driving (ADR 0023): the student node, method `student` in episode.launch.py.

    /observation (offroad_msgs/Observation) -> plan (nav_msgs/Path), speed_limit
        (nav2_msgs/SpeedLimit), decision (offroad_msgs/Plan)

The student decides what the rule program decides, and the baseline's execution carries
it out: for every observation it builds the input with features.py, as training did from
the recording's rows, runs the network on the CPU, and turns its decision (plan_labels.py)
into a route with offroad_follower's `route` on the leader's breadcrumb path of the same
observation, as the baseline does. The route and the speed limit go to a controller node
like the baseline's (offroad_control), and its command through the safety filter (ADR
0014). Nothing is done to the decision after the network: standing still is the
network's own class (model.py). The decision is also published, for the recorder.

The route is built in the robot's frame and placed in odom with the latest pose from
/odom, at the robot's height (the controller transforms it into the robot's tilted frame,
ADR 0018). Until the episode runs it sends no route and a speed limit of 0.

oracle:=true decides nothing: it passes on the shadow teacher's latest decision
(/teacher/decision), turned into the student's numbers and back exactly as labels and
driving do. What it loses against the teacher, the conversion loses, and no student can
win back (ADR 0023's interface check).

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
from offroad_follower.leader_mode import Mode
from offroad_follower.plan import Plan
from offroad_follower.route import route, stands
from offroad_lockstep.participant import Participant, lockstep
from offroad_msgs.msg import EpisodeStatus, Observation
from offroad_msgs.msg import Plan as PlanDecision
from offroad_observation import vector
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from offroad_learning import features
from offroad_learning.plan_labels import in_robot_frame, labels, path_of, target_on

REPORT_EVERY = 600


def to_odom(poses: np.ndarray, pose) -> np.ndarray:
    """Poses (n, 3) x, y, yaw in the frame of the robot at pose (x, y, yaw), to odom."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    x, y = poses[:, 0], poses[:, 1]
    return np.column_stack([pose[0] + c * x - s * y, pose[1] + s * x + c * y,
                            poses[:, 2] + pose[2]])


def plan_on(path, ahead: float, offset: float, speed: float):
    """(the route in the robot's frame, the Plan, robot_s, robot_d) of a decision."""
    target_s, robot_s, robot_d = target_on(path, ahead)
    plan = Plan(Mode.FOLLOW, target_s, speed, offset)
    return route(path, plan, robot_s, robot_d), plan, robot_s, robot_d


class StudentNode(Node):
    def __init__(self):
        super().__init__('student')
        self.oracle = bool(self.declare_parameter('oracle', False).value)
        self.oracle_on_own_path = bool(self.declare_parameter('oracle_on_own_path', False).value)
        # EXPERIMENT: pass on the shadow teacher's own route and speed limit
        self.oracle_route = bool(self.declare_parameter('oracle_route', False).value)
        self.teacher_route, self.teacher_limit = None, 0.0
        if self.oracle_route:
            self.create_subscription(PathMsg, '/teacher/plan', self.on_teacher_route, 10)
            self.create_subscription(SpeedLimit, '/teacher/speed_limit',
                                     self.on_teacher_limit, 10)
        self.stand_threshold = float(self.declare_parameter('stand_threshold', 0.5).value)
        if self.oracle:
            self.config, self.policy = features.FeatureConfig(), None
            self.teacher = None
            self.create_subscription(PlanDecision, '/teacher/decision', self.on_teacher, 10)
            described = "oracle: the shadow teacher's decisions"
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
        self.running = False
        self.pose = None
        self.height = 0.0
        self.seconds = []
        self.plan_publisher = self.create_publisher(PathMsg, 'plan', 1)
        self.limit_publisher = self.create_publisher(SpeedLimit, 'speed_limit', 1)
        self.decision_publisher = self.create_publisher(PlanDecision, 'decision', 10)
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
            self.lockstep.output(self.plan_publisher, self.limit_publisher,
                                 self.decision_publisher)
            self.lockstep.start()
        self.get_logger().info(described)

    def on_status(self, msg: EpisodeStatus):
        running = msg.status == EpisodeStatus.STATUS_RUNNING
        if running and not self.running:
            self.history.clear()     # the frames start with the episode
        self.running = running

    def on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose, self.height = (p.x, p.y, yaw), p.z
        if self.lockstep:
            self.lockstep.saw_odometry(msg.header.stamp)

    def on_teacher(self, msg: PlanDecision):
        self.teacher = msg

    def on_teacher_route(self, msg: PathMsg):
        self.teacher_route = msg

    def on_teacher_limit(self, msg: SpeedLimit):
        self.teacher_limit = msg.speed_limit

    def decide(self, points: np.ndarray, path) -> tuple[float, float, float] | None:
        """(ahead, offset, speed) of this observation, 0 speed to stand; None for none."""
        if self.oracle:
            t = self.teacher
            if t is None:
                return None
            if self.oracle_on_own_path:   # EXPERIMENT: the teacher's numbers on its path
                ahead, offset = t.target_s - t.robot_s, t.offset
            else:
                ahead, offset = labels(path, in_robot_frame((t.target_x, t.target_y),
                                                            self.pose))
            return ahead, offset, 0.0 if t.stand else t.speed
        vec, grid = features.features(np.asarray(self.history), points, self.config)
        decision, _ = self.model.act(self.policy, grid, vec, self.stand_threshold)
        return tuple(float(v) for v in decision)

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
        if self.oracle_route:                  # EXPERIMENT
            limit = SpeedLimit()
            limit.header.stamp = self.get_clock().now().to_msg()
            limit.speed_limit = float(self.teacher_limit) if self.running else 0.0
            self.limit_publisher.publish(limit)
            route_msg = self.teacher_route if (self.running and self.teacher_route) \
                else PathMsg()
            route_msg.header.frame_id = 'odom'
            self.plan_publisher.publish(route_msg)
            return
        t0 = time.perf_counter()
        poses, plan = np.empty((0, 3)), None
        if self.running:
            self.history.append(vector.from_message(msg))
            points = np.stack([msg.leader_path_x, msg.leader_path_y], axis=-1) \
                if len(msg.leader_path_x) else np.zeros((0, 2))
            path = path_of(points)
            if path is not None and self.pose is not None:
                decided = self.decide(points, path)
                if decided is not None:
                    poses, plan, robot_s, robot_d = plan_on(path, *decided)
                    self.publish_decision(path, plan, robot_s, robot_d)
        self.publish(to_odom(poses, self.pose) if len(poses) else poses,
                     plan.speed if plan is not None else 0.0)
        if self.running:
            self.seconds.append(time.perf_counter() - t0)
            if len(self.seconds) % REPORT_EVERY == 0:
                self.report()

    def publish(self, poses: np.ndarray, speed: float):
        """As the rule program's node: the limit first, then the route at the robot's
        height; no route and a limit of 0 to stand still."""
        stamp = self.get_clock().now().to_msg()
        path = PathMsg()
        path.header.stamp, path.header.frame_id = stamp, 'odom'
        for x, y, yaw in poses:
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
        limit.speed_limit = float(speed) if len(poses) else 0.0
        self.limit_publisher.publish(limit)
        self.plan_publisher.publish(path)

    def publish_decision(self, path, plan: Plan, robot_s: float, robot_d: float):
        msg = PlanDecision()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'odom'
        x, y = path.point(plan.target_s, plan.offset)
        msg.target_x, msg.target_y, _ = (float(v) for v in
                                         to_odom(np.array([[x, y, 0.0]]), self.pose)[0])
        msg.stand = bool(stands(plan, robot_s))
        msg.speed = 0.0 if msg.stand else float(plan.speed)
        msg.target_s, msg.offset = float(plan.target_s), float(plan.offset)
        msg.robot_s, msg.robot_d = float(robot_s), float(robot_d)
        self.decision_publisher.publish(msg)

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
