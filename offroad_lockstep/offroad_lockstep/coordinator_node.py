"""The lockstep coordinator (ADR 0024): steps Gazebo 0.05 s at a time and, between
steps, runs the nodes' work stage by stage (schedule.py).

Gazebo starts paused (world.launch.py lockstep:=true). The coordinator
1. waits for Gazebo's clock and for the robot model,
2. waits for every participant to announce itself, but the costmaps' nodes
   (needs_step), which activate only once the robot's transform exists,
3. takes one step, so that it does, and waits for the costmaps' nodes, sending the
   robot's transform from that step again every second: a node that started listening
   later would never get it while Gazebo stands (seen with six episodes at once),
4. takes one more step, so that every participant has the odometry of the first step
   it is ticked at (participant.needs_odometry),
5. then, step after step: for each group of due stages, ticks their nodes and waits
   until all report done; after the safety filter, also until Gazebo's drive has
   acknowledged as many commands as the filter sent; then steps Gazebo by 10 physics
   steps of 5 ms and waits for the clock and the robot's odometry of the new step.

Gazebo is stepped through gz-transport's world control service. The time is read from
ROS's /clock: a gz-transport subscription in the same Python process as the service
request deadlocked (1a, 2026-12-16).

Parameters:
    world           Gazebo world name
    robot           the robot model to wait for
    participants    'stage=/node/name' strings (schedule.STAGES)
    needs_step      node names that announce themselves only after the first step
    drive_ack       wait for Gazebo's drive to acknowledge each command
"""

import math
import time
from collections import defaultdict

import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Header, Int32
from tf2_msgs.msg import TFMessage

from offroad_lockstep import participant as p
from offroad_lockstep.participant import ODOM_PERIOD
from offroad_lockstep.schedule import STEP, parse_participants, plan

PHYSICS_STEPS = 10      # of 5 ms (offroad_worlds, lockstep)
WARN_AFTER = 10.0       # s of real time waiting for a stage
REPORT_EVERY = 400      # steps (20 s of simulated time)
RESEND_EVERY = 1.0      # s of real time, the robot's transform while waiting


def seconds(ns) -> str:
    return 'none' if ns is None else f'{ns * 1e-9:.2f} s'


def nanoseconds(stamp) -> int:
    return Time.from_msg(stamp).nanoseconds


class Coordinator(Node):
    def __init__(self):
        super().__init__('lockstep_coordinator')
        self.world = self.declare_parameter('world', 'terrain').value
        self.robot = self.declare_parameter('robot', 'go2').value
        self.participants = parse_participants(
            self.declare_parameter('participants', ['']).value or [])
        self.needs_step = set(self.declare_parameter('needs_step', ['']).value) - {''}
        self.drive_ack = bool(self.declare_parameter('drive_ack', True).value)
        self.everyone = {n for nodes in self.participants.values() for n in nodes}

        self.clock_ns = None
        self.odom_ns = None
        self.step_reply = None
        self.ready = set()
        self.done = defaultdict(set)   # stamp ns -> node names
        self.acks = 0                  # commands Gazebo's drive has acknowledged
        self.sent = 0                  # commands the safety filter has sent
        self.tick_pub = self.create_publisher(Header, p.TICK, p.QOS)
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Header, p.READY, lambda m: self.ready.add(m.frame_id), p.QOS)
        self.create_subscription(Header, p.DONE, self.on_done, p.QOS)
        self.create_subscription(Int32, '/lockstep/drive_ack', self.on_ack, 10)
        self.robot_tf = None  # the latest /tf message with the robot's transform
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 10)
        self.tf_sub = self.create_subscription(TFMessage, '/tf', self.on_tf, 10)
        self.gz = GzNode()
        self.waited = defaultdict(float)  # stage -> s of real time
        self.get_logger().info(
            f'world {self.world}; stages ' + ', '.join(
                f'{s} {nodes}' for s, nodes in self.participants.items()))

    def on_clock(self, msg):
        self.clock_ns = nanoseconds(msg.clock)

    def on_odom(self, msg):
        self.odom_ns = nanoseconds(msg.header.stamp)

    def on_done(self, msg):
        self.done[nanoseconds(msg.stamp)].add(msg.frame_id)

    def on_tf(self, msg):
        if any(t.child_frame_id.endswith('base_footprint') for t in msg.transforms):
            self.robot_tf = msg

    def on_ack(self, msg):
        self.acks = msg.data

    # Waiting.

    def wait_until(self, condition, what) -> float:
        """Spins until condition() holds; the real time it took. `what` names it in the
        warnings: a string, or a function giving one when the warning is written."""
        start = last_warning = time.monotonic()
        while not condition():
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.monotonic() - last_warning > WARN_AFTER:
                last_warning = time.monotonic()
                said = what() if callable(what) else what
                self.get_logger().warn(f'still waiting for {said}')
        return time.monotonic() - start

    def has_robot(self) -> bool:
        ok, scene = self.gz.request(f'/world/{self.world}/scene/info', Empty(), Empty,
                                    Scene, 1000)
        return ok and any(m.name == self.robot for m in scene.model)

    def step(self):
        request = WorldControl()
        request.pause = True
        request.multi_step = PHYSICS_STEPS
        ok, reply = self.gz.request(f'/world/{self.world}/control', request, WorldControl,
                                    Boolean, 2000)
        self.step_reply = reply.data if ok else None   # only reported (ADR 0024, known issue)
        if not ok:
            raise RuntimeError('the world control service did not answer')

    # Running.

    def start(self) -> int:
        self.wait_until(lambda: self.clock_ns is not None, "Gazebo's clock")
        robot_seen = [False]

        def robot():
            if not robot_seen[0]:
                robot_seen[0] = self.has_robot()
            return robot_seen[0]
        self.wait_until(robot, f'the robot model {self.robot}')
        self.wait_until(lambda: self.everyone - self.needs_step <= self.ready,
                        'participants: ' + ', '.join(sorted(
                            self.everyone - self.needs_step - self.ready)))
        step = self.advance(round(self.clock_ns / (STEP * 1e9)))
        sent = [time.monotonic()]

        def ready():
            if time.monotonic() - sent[0] > RESEND_EVERY and self.robot_tf is not None:
                self.tf_pub.publish(self.robot_tf)
                sent[0] = time.monotonic()
            return self.everyone <= self.ready
        self.wait_until(ready, 'participants: ' + ', '.join(sorted(self.everyone - self.ready)))
        self.destroy_subscription(self.tf_sub)
        # One more step before the first tick: the odometry of the steps so far was sent
        # while some participants were still connecting, and a participant that missed
        # its step's waited for it in vain (2026-12-17).
        step = self.advance(step)
        self.get_logger().info(f'all {len(self.everyone)} participants ready; running')
        return step

    def advance(self, step: int) -> int:
        """Steps Gazebo from the end of `step` to the end of the next."""
        target = (step + 1) * round(STEP * 1e9)
        odom = math.floor((step + 1) * STEP / ODOM_PERIOD + 1e-9) * round(ODOM_PERIOD * 1e9)
        t = time.monotonic()
        self.step()
        self.wait_until(lambda: self.clock_ns is not None and self.clock_ns >= target
                        and self.odom_ns is not None and self.odom_ns >= odom,
                        lambda: f'the clock at {target * 1e-9:.2f} s (clock '
                        f'{seconds(self.clock_ns)}, odometry {seconds(self.odom_ns)} of '
                        f'{odom * 1e-9:.2f} s, the step request answered {self.step_reply})')
        self.waited['gazebo'] += time.monotonic() - t
        return step + 1

    def run_step(self, step: int):
        stamp_ns = step * round(STEP * 1e9)
        stamp = Time(nanoseconds=stamp_ns).to_msg()
        for group in plan(step, self.participants):
            names = set()
            for stage in group:
                names |= set(self.participants[stage.name])
                self.tick_pub.publish(Header(stamp=stamp, frame_id=stage.name))
            label = '+'.join(s.name for s in group)
            self.waited[label] += self.wait_until(
                lambda: names <= self.done[stamp_ns],
                f'{label} at {stamp_ns * 1e-9:.2f} s: ' + ', '.join(
                    sorted(names - self.done[stamp_ns])))
            if any(s.name == 'filter' for s in group) and self.drive_ack:
                self.sent += 1
                sent = self.sent
                self.waited['drive'] += self.wait_until(
                    lambda: self.acks >= sent, f"the drive's acknowledgement {sent}")
        self.done.pop(stamp_ns, None)

    def run(self):
        step = self.start()
        started, steps = time.monotonic(), 0
        while rclpy.ok():
            self.run_step(step)
            step = self.advance(step)
            steps += 1
            if steps % REPORT_EVERY == 0:
                real = time.monotonic() - started
                parts = ', '.join(f'{k} {v / steps * 1e3:.1f}' for k, v in
                                  sorted(self.waited.items(), key=lambda kv: -kv[1]))
                self.get_logger().info(
                    f'{steps * STEP:.0f} s simulated in {real:.1f} s real '
                    f'({steps * STEP / real:.2f}x); ms per step: {parts}')


def main():
    rclpy.init()
    node = Coordinator()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
