"""The rule program as a ROS node (ADR 0018).

Every 0.1 s of simulated time from the end of the warm-up, it builds a View, runs the
rule program, and publishes the route to the target (nav_msgs/Path on `plan`) and the
speed limit (nav2_msgs/SpeedLimit on `speed_limit`) for the controller node
(offroad_control), the plan's reasons (std_msgs/String on `reasons`), and the decision
itself (offroad_msgs/Plan on `decision`): its target in odom, its speed limit and
whether it stands still, recorded as the student's labels (ADR 0023).

The route lies at the robot's own height. Nav2's controllers transform it into the
robot's frame, which tilts with the slope; a route at height 0 with the robot 5.6 m lower
and rolled 9.5 degrees came out up to meters off, the carrot behind the robot, and RPP
backed up the whole episode.

Inputs, by the parameter `inputs`:

- `truth`, the interim ones of the controller's trial (phase 2.c), until the teacher's
  (phase 2.e): the trail, and everyone's true position and script state from
  /team/ground_truth, with velocities differenced from the positions.
- `baseline` (phase 2.d, baseline.py): the leader from the beacon (its true position on
  /team/ground_truth, ADR 0009), the path of breadcrumbs it leaves, the people from the
  detector (/team/detections, in the robot's frame), remembered `memory_time` s out of
  sight, and no script states. Detections are placed in odom with the robot's pose in
  TF at their stamp, the pose the detector computed them from: the latest pose, from a
  turning robot, put someone standing still 0.27 m off, fast enough to seem walking.
"""

import collections
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as PathMsg
from offroad_lockstep.participant import Participant, every, lockstep
from offroad_msgs.msg import EpisodeStatus, PersonArray, PersonDetectionArray
from offroad_msgs.msg import Plan as PlanDecision
from offroad_team.team import LEADER_ID, WARMUP, State
from offroad_team.trail import Trail
from offroad_worlds.dem import DEFAULT, DemTerrain
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from offroad_follower.baseline import MEMORY_TIME, BaselineInputs
from offroad_follower.route import route, stands, target
from offroad_follower.rules import RuleProgram
from offroad_follower.tracks import Tracks
from offroad_follower.view import PersonView, View

PERIOD = 0.1  # s of simulated time


class FollowerNode(Node):
    def __init__(self):
        super().__init__('follower')
        terrain = self.declare_parameter('terrain', DEFAULT).value
        self.trail = Trail(DemTerrain(terrain).trail)
        self.inputs = self.declare_parameter('inputs', 'truth').value
        if self.inputs not in ('truth', 'baseline'):
            raise ValueError(f'inputs {self.inputs}: expected truth or baseline')
        self.baseline = BaselineInputs(
            float(self.declare_parameter('memory_time', MEMORY_TIME).value))
        # EXPERIMENT (phase 3, 2026-12-15): the route on the path smoothed by a moving
        # average of this half-width in m; 0 for none.
        self.smooth_route = float(self.declare_parameter('smooth_route', 0.0).value)
        self.detections = {}  # id -> (x, y) in odom
        self.pending_detections = collections.deque(maxlen=5)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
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
        if self.inputs == 'baseline':
            self.create_subscription(PersonDetectionArray, '/team/detections',
                                     self.on_detections, 10)
        self.plan_publisher = self.create_publisher(PathMsg, 'plan', 1)
        self.limit_publisher = self.create_publisher(SpeedLimit, 'speed_limit', 1)
        self.reasons_publisher = self.create_publisher(String, 'reasons', 10)
        self.decision_publisher = self.create_publisher(PlanDecision, 'decision', 10)
        self._last_reasons = None
        # Lockstep (ADR 0024): the coordinator's ticks instead of the timer.
        self.lockstep = Participant(self) if lockstep(self) else None
        if self.lockstep:
            self.lockstep.needs_odometry()  # its step's, before a stage
            # and the robot's transform of the step, so that detections up to it place
            # (the detector's frame)
            self.lockstep.needs_transform(self.tf_buffer, 'odom', 'base_footprint')
        every(self, PERIOD, self.on_timer, 'decide', self.lockstep)
        if self.lockstep:
            self.lockstep.output(self.plan_publisher, self.limit_publisher,
                                 self.decision_publisher)
            self.lockstep.start()

    def on_status(self, msg: EpisodeStatus):
        if msg.status == EpisodeStatus.STATUS_RUNNING:
            self.start = msg.start_time

    def on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        self.height = p.z
        if self.lockstep:
            self.lockstep.saw_odometry(msg.header.stamp)

    def on_people(self, msg: PersonArray):
        self.people = msg.people

    def on_detections(self, msg: PersonDetectionArray):
        self.pending_detections.append(msg)

    def place_detections(self):
        """The newest detections TF can place, into odom with the pose at their time.
        Detections often arrive before TF has that pose: they wait for a later step,
        and the last ones placed stand until then."""
        pending = list(self.pending_detections)
        for k in range(len(pending) - 1, -1, -1):  # the newest first
            msg = pending[k]
            try:
                transform = self.tf_buffer.lookup_transform(
                    'odom', msg.header.frame_id, Time.from_msg(msg.header.stamp)).transform
            except TransformException:
                continue
            q, p = transform.rotation, transform.translation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            c, s = math.cos(yaw), math.sin(yaw)
            self.detections = {d.id: (p.x + c * d.x - s * d.y, p.y + s * d.x + c * d.y)
                               for d in msg.detections}
            self.pending_detections = collections.deque(pending[k + 1:], maxlen=5)
            return
    def on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start is None or self.pose is None or not self.people:
            return
        if self.inputs == 'baseline':
            view = self.baseline_view(now)
        else:
            view = self.truth_view(now)
        if view is None:
            return
        plan = self.program.step(view)
        robot_s, robot_d = view.path.project(self.pose[0], self.pose[1])
        if self.smooth_route > 0 and len(view.path.xy) >= 3:   # EXPERIMENT
            from offroad_follower.path import Breadcrumbs
            from offroad_follower.plan import replace
            from offroad_team.trail import _smooth
            smooth = Breadcrumbs.from_points(_smooth(view.path.xy, self.smooth_route))
            tx, ty = view.path.point(plan.target_s, plan.offset)
            target_s, offset = smooth.project(tx, ty)
            rs, rd = smooth.project(self.pose[0], self.pose[1])
            moved = replace(plan, target_s=rs + (plan.target_s - robot_s), offset=offset)
            self.publish(route(smooth, moved, rs, rd), plan.speed)
        else:
            self.publish(route(view.path, plan, robot_s, robot_d), plan.speed)
        self.publish_decision(view.path, plan, robot_s, robot_d)
        reasons = '; '.join(plan.reasons)
        if reasons != self._last_reasons:
            self.reasons_publisher.publish(String(data=f'{now:.1f} {reasons}'))
            self._last_reasons = reasons

    def truth_view(self, now: float) -> View | None:
        self.tracks.update(now, {p.id: (p.position.x, p.position.y) for p in self.people})
        if now < self.start + WARMUP:
            return None
        people = {p.id: PersonView(p.id, p.position.x, p.position.y,
                                   *self.tracks.velocity(p.id), State(p.state))
                  for p in self.people}
        return View(now, self.pose, self.trail, people[LEADER_ID],
                    tuple(v for pid, v in sorted(people.items()) if pid != LEADER_ID))

    def baseline_view(self, now: float) -> View | None:
        leader = next(p for p in self.people if p.id == LEADER_ID)  # the beacon
        self.place_detections()
        seen = {pid: xy for pid, xy in self.detections.items() if pid != LEADER_ID}
        view = self.baseline.view(now, self.pose, (leader.position.x, leader.position.y), seen)
        return view if now >= self.start + WARMUP else None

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

    def publish_decision(self, path, plan, robot_s: float, robot_d: float):
        msg = PlanDecision()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'odom'
        msg.target_x, msg.target_y = (float(v) for v in target(path, plan))
        msg.stand = bool(stands(plan, robot_s))
        msg.speed = 0.0 if msg.stand else float(plan.speed)
        msg.target_s, msg.offset = float(plan.target_s), float(plan.offset)
        msg.robot_s, msg.robot_d = float(robot_s), float(robot_d)
        self.decision_publisher.publish(msg)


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
