"""A node's side of lockstep (ADR 0024), for Python nodes.

In lockstep the coordinator, not a timer, says when a node works: it sends a tick (a
std_msgs/Header: the stage's name and the step's time) and waits for every node of the
stage to report done (the node's name and the same time). A Participant runs the node's
callback for the stage, then waits until every subscriber has the messages the node
published (Publisher.wait_for_all_acked), so that the next stage's nodes, ticked after
this report, already hold them, and reports done.

Two details keep the order fixed:
- The tick waits until the node's own clock has reached the tick's time: /clock and the
  tick are separate topics, and either may come first.
- The tick subscription is made last (start()), after the node's other subscriptions:
  the executor takes ready subscriptions in the order they were made, so messages that
  arrived with the tick are taken first.

Until its first tick, the participant announces itself on /lockstep/ready every 0.5 s of
real time, once the node says it is ready (ready=False and set_ready() for nodes that
need time first, as the team spawning the people).

Lockstep is on when the node's parameter lockstep is true; its default is the
environment variable OFFROAD_LOCKSTEP (episode.launch.py sets it for every node: a
launch-wide SetParameter replaced other nodes' parameters, the team's seed among them).
Without lockstep, every(...) makes an ordinary timer and nothing here runs.
"""

import os
import time

from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Header

TICK = '/lockstep/tick'
DONE = '/lockstep/done'
READY = '/lockstep/ready'
QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
ACK_TIMEOUT = Duration(seconds=10.0)
# Gazebo's odometry and the robot's transform, 50 Hz: they come from Gazebo, not from a
# stage, so a node reading them in a stage waits for those of its step (odom_time).
ODOM_PERIOD = 0.02  # s
INPUT_TIMEOUT = 5.0  # s of real time


def odom_time(stamp_ns: int) -> Time:
    """The time of the latest odometry at or before a step's time (ns)."""
    period = round(ODOM_PERIOD * 1e9)
    return Time(nanoseconds=(stamp_ns // period) * period)

def from_environment() -> bool:
    return os.environ.get('OFFROAD_LOCKSTEP', '').lower() in ('1', 'true')


def lockstep(node) -> bool:
    """The node's lockstep parameter, declared here if the node has not."""
    if not node.has_parameter('lockstep'):
        node.declare_parameter('lockstep', from_environment())
    return bool(node.get_parameter('lockstep').value)


class Participant:
    def __init__(self, node, ready: bool = True):
        self.node = node
        self.name = node.get_fully_qualified_name()
        self.callbacks = {}      # stage -> callback()
        self.outputs = []        # publishers whose messages subscribers must hold
        self.pending = []        # (stage, stamp) ticks ahead of the node's clock
        self.stamp = None        # the time of the tick being worked on
        self.ready = ready
        self.ticked = False
        self.done_pub = node.create_publisher(Header, DONE, QOS)
        self.ready_pub = node.create_publisher(Header, READY, QOS)
        self._jump = None
        self._announce = None
        self._odometry = False   # whether a stage waits for its step's odometry
        self._odom_ns = None     # the stamp of the latest odometry the node has taken
        self._transforms = []    # (tf2 buffer, target frame, source frame) to wait for
        self._retry = None       # a timer checking again while a stage waits for them
        self._waiting = None     # (stamp ns, steady s) of the stage waiting for inputs

    def on(self, stage: str, callback):
        self.callbacks[stage] = callback

    def output(self, *publishers):
        self.outputs.extend(publishers)

    def set_ready(self):
        self.ready = True

    def needs_odometry(self):
        """Every stage waits until the node has taken the odometry of its step (the
        latest at or before its time), which it tells with saw_odometry: Gazebo's
        odometry comes from no stage, so nothing else makes it arrive before the tick,
        and a node now and then worked from the step before's (2026-12-17)."""
        self._odometry = True

    def needs_transform(self, buffer, target: str, *sources: str):
        """Every stage waits until `buffer` (a tf2_ros Buffer the node's listener
        fills) has the transforms from `sources` to `target` at its step's odometry
        time: the robot's transform comes from Gazebo, as its odometry does, and a node
        reading the latest one now and then had the step before's (2026-12-17)."""
        self._transforms.extend((buffer, target, source) for source in sources)

    def saw_odometry(self, stamp):
        """The node has taken odometry stamped `stamp` (builtin_interfaces Time); call
        it at the end of the node's odometry callback."""
        self._odom_ns = Time.from_msg(stamp).nanoseconds
        self._run_pending()

    def start(self):
        """Subscribe to the ticks. Call it after the node's other subscriptions."""
        self._check_inputs()
        self._jump = self.node.get_clock().create_jump_callback(
            JumpThreshold(min_forward=Duration(nanoseconds=1), min_backward=None,
                          on_clock_change=False),
            post_callback=lambda _jump: self._run_pending())
        self.node.create_subscription(Header, TICK, self._on_tick, QOS)
        self._announce = self.node.create_timer(
            0.5, self._on_announce, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def report(self, stamp):
        """Done at `stamp` (a builtin_interfaces Time): for nodes that work on a message,
        not on a tick."""
        for publisher in self.outputs:
            if not publisher.wait_for_all_acked(ACK_TIMEOUT):
                self.node.get_logger().warn(f'{publisher.topic_name}: not acknowledged')
        self.done_pub.publish(Header(stamp=stamp, frame_id=self.name))

    # Internals.

    def _on_announce(self):
        if self.ready and not self.ticked:
            self.ready_pub.publish(Header(frame_id=self.name))

    def _on_tick(self, msg: Header):
        if msg.frame_id not in self.callbacks:
            return
        self.ticked = True
        self.pending.append((msg.frame_id, msg.stamp))
        self._run_pending()

    def _run_pending(self):
        now = self.node.get_clock().now().nanoseconds
        while self.pending and self._can_run(Time.from_msg(self.pending[0][1]).nanoseconds,
                                             now):
            stage, stamp = self.pending.pop(0)
            self.stamp = stamp
            # A callback that returns False reports later itself, with report(self.stamp):
            # the team, once Gazebo has answered its moves.
            if self.callbacks[stage]() is not False:
                self.report(stamp)


    def _can_run(self, stamp_ns: int, now: int) -> bool:
        if stamp_ns > now:
            return False
        if self._odometry and (
                self._odom_ns is None or self._odom_ns < odom_time(stamp_ns).nanoseconds):
            self._arm_retry()
            return self._gave_up(stamp_ns)
        when = odom_time(stamp_ns)
        if all(buffer.can_transform(target, source, when)
               for buffer, target, source in self._transforms):
            return True
        return self._gave_up(stamp_ns)

    def _gave_up(self, stamp_ns: int) -> bool:
        """After INPUT_TIMEOUT of real time the stage runs without its step's inputs, with
        a warning: a run that never ends would be worse than one that is not repeatable."""
        now = time.monotonic()
        if self._waiting is None or self._waiting[0] != stamp_ns:
            self._waiting = (stamp_ns, now)
        if now - self._waiting[1] > INPUT_TIMEOUT:
            self.node.get_logger().warn(
                f'lockstep: no odometry or transform of the step at {stamp_ns * 1e-9:.2f} s')
            return True
        self._arm_retry()
        return False

    def _arm_retry(self):
        # Nothing else calls again while the simulation stands: check every millisecond.
        if self._retry is None:
            self._retry = self.node.create_timer(
                0.001, self._on_retry, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_retry(self):
        self._run_pending()
        if not self.pending and self._retry is not None:
            self.node.destroy_timer(self._retry)
            self._retry = None

    def _check_inputs(self):
        """A node that reads Gazebo's odometry or transforms must wait for its step's:
        without, it raises, so that no node forgets (2026-12-17)."""
        topics = {s.topic_name for s in self.node.subscriptions}
        if '/odom' in topics and not self._odometry:
            raise RuntimeError(f'{self.name}: reads /odom in lockstep without '
                               'needs_odometry()')
        if '/tf' in topics and not self._transforms:
            raise RuntimeError(f'{self.name}: reads /tf in lockstep without '
                               'needs_transform()')


def every(node, period: float, callback, stage: str, participant: Participant | None):
    """A timer of `period` s, or, in lockstep, the callback on the stage's ticks."""
    if participant is None:
        return node.create_timer(period, callback)
    participant.on(stage, callback)
    return None
