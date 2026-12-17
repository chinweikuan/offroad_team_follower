"""Starts and ends an episode (ADR 0013), on /episode/status.

The simulation runs over 20 times faster than real time, while the other nodes take
seconds of real time to be ready, so the episode starts only once they are: an
observation with seen terrain, the detector's output, the robot's pose, and the team, the
recorder and the safety filter running; with require_command, also a command on
/cmd_vel_raw, and with require_teacher_command, one on /teacher/cmd_vel. The team stands
still until then and counts its time from the start.

require_command is for methods slow to start that send commands before the episode does:
the rule program's controller node (offroad_control) publishes zero commands from the
moment it is active, and activating waits for the robot's transforms. Without it, the
robot sent no command for up to 13 s after the start in a third to a half of the
episodes, while the team walked off (ADR 0013, note of 2026-12-12).
require_teacher_command does the same for the teacher in shadow mode (ADR 0018), so that
every row of the episode has its label: beside the trail method, which needs no wait,
the teacher's first command came 2.5 s after the warm-up in one episode of seven.

While running, every 0.1 s of simulated time, the monitor checks the end conditions
(ending.py) on the robot's true pose (/odom) and the people's (/team/ground_truth), and
publishes the reason when one holds. The episode runner stops everything when it sees
it.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from offroad_lockstep.participant import Participant, every, lockstep
from offroad_msgs.msg import EpisodeStatus, Observation, Person, PersonArray
from offroad_msgs.msg import PersonDetectionArray
from offroad_team.team import LEADER_ID, ROUTE_END_MARGIN
from offroad_team.trail import Trail
from offroad_worlds.dem import DEFAULT, DemTerrain
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from offroad_episode.ending import FAILURES, End, Ending, Sample

PERIOD = 0.1  # s of simulated time
REQUIRED_NODES = ('team', 'episode_recorder', 'safety_filter')


class MonitorNode(Node):
    def __init__(self):
        super().__init__('episode_monitor')
        terrain = DemTerrain(self.declare_parameter('terrain', DEFAULT).value)
        self.required_nodes = list(
            self.declare_parameter('required_nodes', list(REQUIRED_NODES)).value)
        self.require_command = bool(self.declare_parameter('require_command', False).value)
        self.command = False
        self.require_teacher_command = bool(
            self.declare_parameter('require_teacher_command', False).value)
        self.teacher_command = False
        self.trail = Trail(terrain.trail)
        self.route_end = self.trail.length - ROUTE_END_MARGIN
        self.ending = Ending(terrain.length_x / 2, terrain.length_y / 2)

        self.odom = None
        self.people = None
        self.detections = False
        self.terrain_seen = False
        self.status = EpisodeStatus(status=EpisodeStatus.STATUS_WAITING, start_time=-1.0)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(EpisodeStatus, '/episode/status', latched)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(PersonArray, '/team/ground_truth', self.on_people, 10)
        self.create_subscription(PersonDetectionArray, '/team/detections', self.on_detections, 10)
        self.create_subscription(Observation, '/observation', self.on_observation, 10)
        self.create_subscription(Twist, '/cmd_vel_raw', self.on_command, 10)
        self.create_subscription(Twist, '/teacher/cmd_vel', self.on_teacher_command, 10)
        self.publish()
        # Lockstep (ADR 0024): the coordinator's ticks instead of the timer.
        self.lockstep = Participant(self) if lockstep(self) else None
        if self.lockstep:
            self.lockstep.needs_odometry()  # its step's, before a stage
        every(self, PERIOD, self.on_timer, 'monitor', self.lockstep)
        if self.lockstep:
            self.lockstep.output(self.publisher)
            self.lockstep.start()

    def on_odom(self, msg):
        self.odom = msg
        if self.lockstep:
            self.lockstep.saw_odometry(msg.header.stamp)

    def on_people(self, msg):
        self.people = msg

    def on_detections(self, _msg):
        self.detections = True

    def on_command(self, _msg):
        self.command = True

    def on_teacher_command(self, _msg):
        self.teacher_command = True

    def on_observation(self, msg):
        self.terrain_seen = self.terrain_seen or max(msg.terrain_seen, default=0.0) > 0.0

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def publish(self):
        self.status.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.status)

    def on_timer(self):
        if self.status.status == EpisodeStatus.STATUS_WAITING:
            missing = self.missing()
            if missing:
                self.get_logger().info(f'waiting for {", ".join(missing)}',
                                       throttle_duration_sec=5.0)
                return
            self.status.status = EpisodeStatus.STATUS_RUNNING
            self.status.start_time = self.now()
            self.get_logger().info(f'episode started at {self.status.start_time:.1f} s')
            self.publish()
        elif self.status.status == EpisodeStatus.STATUS_RUNNING:
            end, detail = self.ending.update(self.sample())
            if end != End.NONE:
                self.status.status = EpisodeStatus.STATUS_ENDED
                self.status.end = int(end)
                self.status.failure = end in FAILURES
                self.status.detail = detail
                self.get_logger().info(f'episode ended: {end.name.lower()}, {detail}')
                self.publish()

    def missing(self) -> list[str]:
        missing = []
        if self.odom is None:
            missing.append('/odom')
        if self.people is None:
            missing.append('/team/ground_truth')
        if not self.detections:
            missing.append('/team/detections')
        if not self.terrain_seen:
            missing.append('an observation with terrain')
        if self.require_command and not self.command:
            missing.append('a command on /cmd_vel_raw')
        if self.require_teacher_command and not self.teacher_command:
            missing.append('a command on /teacher/cmd_vel')
        names = self.get_node_names()
        missing += [f'node {n}' for n in self.required_nodes if n not in names]
        return missing

    def sample(self) -> Sample:
        pose = self.odom.pose.pose
        q = pose.orientation
        up_z = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)  # the body's z axis, vertical part
        leader = next(p for p in self.people.people if p.id == LEADER_ID)
        lx, ly = leader.position.x, leader.position.y
        leader_s = self.trail.project(lx, ly)[0]
        at_end = leader.state == Person.STATE_STOPPED and leader_s >= self.route_end - 0.05
        return Sample(
            time=self.now() - self.status.start_time,
            robot_x=pose.position.x, robot_y=pose.position.y,
            tilt=math.acos(max(-1.0, min(1.0, up_z))),
            leader_ahead=leader_s - self.trail.project(pose.position.x, pose.position.y)[0],
            leader_walking=leader.state == Person.STATE_WALKING,
            leader_at_route_end=at_end)


def main():
    rclpy.init()
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
