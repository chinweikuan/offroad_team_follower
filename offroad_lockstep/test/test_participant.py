"""The Python participant with ROS: ticks, the clock, reports (ADR 0024)."""

import os

import pytest
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Header, String

from offroad_lockstep import participant as p


@pytest.fixture
def ros():
    os.environ['ROS_DOMAIN_ID'] = '87'
    rclpy.init()
    yield
    rclpy.try_shutdown()


def stamp(seconds: float) -> TimeMsg:
    return TimeMsg(sec=int(seconds), nanosec=round((seconds % 1) * 1e9))


class World:
    """The node under test with a participant, and a harness for clock, ticks, reports."""

    def __init__(self, lockstep=True, stage='decide'):
        self.node = Node('worker', parameter_overrides=[
            Parameter('use_sim_time', value=True), Parameter('lockstep', value=lockstep)])
        self.out = self.node.create_publisher(String, '/worker/out', 10)
        self.calls = []
        self.participant = p.Participant(self.node) if p.lockstep(self.node) else None
        p.every(self.node, 0.1, self.work, stage, self.participant)
        if self.participant:
            self.participant.output(self.out)
            self.participant.start()
        self.harness = Node('harness')
        self.clock = self.harness.create_publisher(Clock, '/clock', 10)
        self.tick = self.harness.create_publisher(Header, p.TICK, p.QOS)
        self.done, self.ready, self.seen = [], [], []
        self.harness.create_subscription(Header, p.DONE, self.done.append, p.QOS)
        self.harness.create_subscription(Header, p.READY, self.ready.append, p.QOS)
        self.harness.create_subscription(String, '/worker/out', self.seen.append, 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.harness)

    def work(self):
        now = self.node.get_clock().now().nanoseconds * 1e-9
        self.calls.append(now)
        self.out.publish(String(data=f'{now:.2f}'))

    def spin(self, until, limit=100):
        for _ in range(limit):
            if until():
                return True
            self.executor.spin_once(timeout_sec=0.05)
        return until()

    def set_clock(self, seconds):
        self.clock.publish(Clock(clock=stamp(seconds)))


def test_announces_itself_until_the_first_tick(ros):
    world = World()
    assert world.spin(lambda: world.ready)
    assert world.ready[0].frame_id == '/worker'


def test_a_tick_ahead_of_the_clock_waits_for_it(ros):
    world = World()
    world.spin(lambda: world.ready)
    world.set_clock(1.0)
    world.spin(lambda: world.node.get_clock().now().nanoseconds == 1_000_000_000)
    world.tick.publish(Header(stamp=stamp(1.05), frame_id='decide'))
    world.spin(lambda: False, limit=10)
    assert world.calls == [] and world.done == []
    world.set_clock(1.05)
    assert world.spin(lambda: world.done)
    assert world.calls == [pytest.approx(1.05)]
    assert world.done[0].frame_id == '/worker'
    assert (world.done[0].stamp.sec, world.done[0].stamp.nanosec) == (1, 50_000_000)
    # The output was published before the report.
    assert world.spin(lambda: world.seen) and world.seen[0].data == '1.05'


def test_ticks_of_other_stages_are_ignored(ros):
    world = World()
    world.set_clock(2.0)
    world.spin(lambda: world.node.get_clock().now().nanoseconds > 0)
    world.tick.publish(Header(stamp=stamp(2.0), frame_id='control'))
    world.spin(lambda: False, limit=10)
    assert world.calls == [] and world.done == []


def test_a_callback_that_returns_false_reports_later(ros):
    world = World()
    world.participant.on('move_people', lambda: False)
    world.set_clock(3.0)
    world.spin(lambda: world.node.get_clock().now().nanoseconds > 0)
    world.tick.publish(Header(stamp=stamp(3.0), frame_id='move_people'))
    world.spin(lambda: False, limit=10)
    assert world.done == []
    world.participant.report(world.participant.stamp)
    assert world.spin(lambda: world.done)
    assert world.done[0].stamp.sec == 3


def test_without_lockstep_a_timer(ros):
    world = World(lockstep=False)
    assert world.participant is None
    world.set_clock(5.0)
    world.spin(lambda: world.node.get_clock().now().nanoseconds > 0)
    world.set_clock(5.2)
    assert world.spin(lambda: world.calls)
    assert world.done == [] and world.ready == []


def test_the_environment_turns_lockstep_on(ros, monkeypatch):
    monkeypatch.setenv('OFFROAD_LOCKSTEP', 'true')
    node = Node('plain', parameter_overrides=[Parameter('use_sim_time', value=True)])
    assert p.lockstep(node)
    monkeypatch.setenv('OFFROAD_LOCKSTEP', '')
    other = Node('other')
    assert not p.lockstep(other)


def test_odom_time_is_the_latest_odometry_at_or_before_a_step():
    assert p.odom_time(150_000_000).nanoseconds == 140_000_000
    assert p.odom_time(100_000_000).nanoseconds == 100_000_000
    assert p.odom_time(0).nanoseconds == 0


def test_a_stage_that_needs_odometry_waits_for_the_steps(ros):
    world = World()
    world.participant.needs_odometry()
    world.set_clock(1.05)
    world.spin(lambda: world.node.get_clock().now().nanoseconds == 1_050_000_000)
    world.tick.publish(Header(stamp=stamp(1.05), frame_id='decide'))
    world.spin(lambda: False, limit=10)
    world.participant.saw_odometry(stamp(1.02))   # the step before's
    world.spin(lambda: False, limit=10)
    assert world.calls == [] and world.done == []
    world.participant.saw_odometry(stamp(1.04))   # the latest at or before 1.05
    assert world.spin(lambda: world.done)
    assert world.calls == [pytest.approx(1.05)]


def test_a_node_reading_gazebo_state_must_wait_for_its_steps(ros):
    from nav_msgs.msg import Odometry
    from tf2_ros import Buffer, TransformListener
    node = Node('reader', parameter_overrides=[Parameter('use_sim_time', value=True)])
    node.create_subscription(Odometry, '/odom', lambda _: None, 10)
    with pytest.raises(RuntimeError, match='needs_odometry'):
        p.Participant(node).start()
    other = Node('looker', parameter_overrides=[Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    TransformListener(buffer, other)
    with pytest.raises(RuntimeError, match='needs_transform'):
        p.Participant(other).start()
    declared = p.Participant(other)
    declared.needs_transform(buffer, 'odom', 'base_footprint')
    declared.start()
