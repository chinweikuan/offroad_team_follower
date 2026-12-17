"""Records one episode at the observation rate and saves it as a .npz file on shutdown.

Each observation on /observation adds one row with what was latest at that moment:

    time            s, the observation's stamp
    vector          the policy input (vector.py), with vector_version
    linear_velocity, angular_velocity, roll, pitch, leader (x, y),
    member_detected, member_zone, member_xy, terrain_cost, terrain_seen
                    the observation's fields; members in slot order (member_ids)
    leader_path, leader_path_length
                    the leader's path relative to the robot (ADR 0022): its first
                    PATH_POINTS points from behind the robot, NaN after the last; how
                    many it had, 0 before the episode starts
    cmd             (linear, angular) of the latest /cmd_vel, NaN before the first.
                    A method driven by the observation answers row k in row k + 1;
                    the teacher, at 20 Hz on its own inputs, has its command nearest
                    in time to row k in row k itself (offroad_learning).
    cmd_raw, filter_cause
                    from the latest /safety/filter (ADR 0014): the method's command
                    before the filter, NaN when there was none, and why the filter
                    changed it (offroad_msgs/SafetyFilter CAUSE_*); NaN and NO_FILTER
                    before the first
    teacher_cmd     (linear, angular) of the latest /teacher/cmd_vel, the teacher's
                    command in shadow mode (ADR 0018): what it would send, never sent;
                    NaN without the teacher and before its first
    speed_limit     m/s, the latest /speed_limit (nav2_msgs/SpeedLimit) of the rule
                    program (ADR 0018), NaN for methods without one and before the first
    terrain_map_time
                    the stamp of the latest /terrain/grid_map, the map the observation's
                    terrain comes from: the row's time less it is how old that map's
                    point cloud was (ADR 0024). NaN before the first
    plan, teacher_plan
                    the latest decision of the rule program that drives (/decision)
                    and of the teacher in shadow mode (/teacher/decision), each a row
                    of PLAN_COLUMNS (offroad_msgs/Plan; saved as plan_columns): its
                    time, its target in odom, its speed limit, 1 if it stands still,
                    and the same on its own path. NaN without one and before the
                    first. The student's labels (ADR 0023)
    route, route_length, route_time; teacher_route, teacher_route_length,
    teacher_route_time
                    the latest route the driving program handed its controller
                    (/plan) and the shadow teacher's (/teacher/plan): its points in
                    odom, ROUTE_SPACING m apart along it from the robot, ROUTE_POINTS
                    at most, NaN after its end; its length in m, 0 for no route
                    (standing still); its stamp. NaN before the first
    robot_pose      true (x, y, z, roll, pitch, yaw) from /odom, for the metrics
    robot_twist     true (linear, angular) velocity
    people_ids, people_xyz, people_state
                    true positions and what each person is doing, from
                    /team/ground_truth; NaN and 0 before the first

and, for every /terrain/grid_map received (ADR 0024):

    terrain_map_stamps, terrain_map_received
                    its stamp (its point cloud's) and the simulated time it arrived; the
                    difference is the terrain map's latency, which grows with the
                    simulation's speed, as the point cloud's rendering and the map's
                    processing take real time

and, once per episode, the latest of:

    episode_start, end, end_detail, failure
                    from /episode/status (ADR 0013): the simulated time the episode
                    started, why it ended (offroad_msgs/EpisodeStatus END_*); -1 and 0
                    if it never started or ended
    scenario, seed, event_status, event_start_time, event_person_ids
                    from /team/event (ADR 0012)

Rows before episode_start + the warm-up are not part of the episode's metrics. Rows are
written in memory and saved once, when the node shuts down. One run of the node is one
episode.
"""

import math
import os
import signal
import struct
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from grid_map_msgs.msg import GridMap
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as PathMsg
from offroad_lockstep.participant import Participant, lockstep
from offroad_msgs.msg import (
    EpisodeStatus, Observation, PersonArray, Plan, SafetyFilter, TeamEvent,
)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from offroad_observation import vector
from offroad_observation.builder_node import euler

NAN2 = (math.nan, math.nan)
NO_FILTER = 255  # filter_cause before the first /safety/filter
PLAN_COLUMNS = ('time', 'target_x', 'target_y', 'speed', 'stand', 'target_s', 'offset',
                'robot_s', 'robot_d')
NO_PLAN = (math.nan,) * len(PLAN_COLUMNS)
ROUTE_POINTS = 96   # the route's first 24 m, ROUTE_SPACING apart: the teacher's longest
#                   in lockstep was 22 m (16 m held 98.6 % of rows, 2026-12-17)
ROUTE_SPACING = 0.25  # m
NO_ROUTE = (np.full((ROUTE_POINTS, 2), np.nan, dtype=np.float32), math.nan, math.nan)
PATH_POINTS = 64  # the leader's path from 10 m behind the robot (KEEP_BEHIND) to its far
#                   end, about 1 m apart: up to the leader 54 m ahead


def stamp_of(raw: bytes) -> float:
    """The header stamp of a serialized message whose first field is its header: after
    CDR's 4-byte encapsulation, whose second byte is odd for little-endian, int32 sec
    and uint32 nanosec."""
    sec, nanosec = struct.unpack_from('<iI' if raw[1] & 1 else '>iI', raw, 4)
    return sec + nanosec * 1e-9


def plan_row(msg: Plan) -> tuple:
    """A decision as a row of PLAN_COLUMNS."""
    return (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg.target_x,
            msg.target_y, msg.speed, float(msg.stand), msg.target_s, msg.offset, msg.robot_s,
            msg.robot_d)


def resampled_route(msg: PathMsg) -> tuple:
    """(points (ROUTE_POINTS, 2) every ROUTE_SPACING m along the route from its start,
    NaN after its end; its length in m; its stamp)."""
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    out = np.full((ROUTE_POINTS, 2), np.nan, dtype=np.float32)
    xy = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
    if len(xy) < 2:
        return out, 0.0, stamp
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])
    at = np.arange(ROUTE_POINTS) * ROUTE_SPACING
    at = at[at <= s[-1]]
    out[:len(at), 0] = np.interp(at, s, xy[:, 0])
    out[:len(at), 1] = np.interp(at, s, xy[:, 1])
    return out, float(s[-1]), stamp


def padded_path(msg: Observation) -> np.ndarray:
    """The leader's path, (PATH_POINTS, 2), NaN after its last point."""
    out = np.full((PATH_POINTS, 2), np.nan, dtype=np.float32)
    n = min(len(msg.leader_path_x), PATH_POINTS)
    out[:n, 0] = msg.leader_path_x[:n]
    out[:n, 1] = msg.leader_path_y[:n]
    return out


class RecorderNode(Node):
    def __init__(self):
        super().__init__('episode_recorder')
        self.output_dir = Path(self.declare_parameter('output_dir', '/tmp/offroad_episodes').value)
        self.name = self.declare_parameter('episode', '').value or datetime.now().strftime(
            'episode_%Y%m%d_%H%M%S')
        self.cmd = NAN2
        self.cmd_raw = NAN2
        self.filter_cause = NO_FILTER
        self.teacher_cmd = NAN2
        self.speed_limit = math.nan
        self.plan = NO_PLAN
        self.teacher_plan = NO_PLAN
        self.route = NO_ROUTE
        self.teacher_route = NO_ROUTE
        self.odom = None
        self.people = None  # {id: (x, y, z)}
        self.people_ids = None  # fixed by the first message
        self.states = None  # {id: state}
        self.status = None  # the latest EpisodeStatus
        self.event = None  # the latest TeamEvent
        self.rows = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(EpisodeStatus, '/episode/status', self.on_status, latched)
        self.create_subscription(TeamEvent, '/team/event', self.on_event, latched)
        self.create_subscription(Observation, '/observation', self.on_observation, 50)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Twist, '/teacher/cmd_vel', self.on_teacher_cmd, 10)
        self.create_subscription(SafetyFilter, '/safety/filter', self.on_filter, 10)
        self.create_subscription(SpeedLimit, '/speed_limit', self.on_speed_limit, 10)
        self.create_subscription(Plan, '/decision', self.on_plan, 10)
        self.create_subscription(Plan, '/teacher/decision', self.on_teacher_plan, 10)
        self.create_subscription(PathMsg, '/plan', self.on_route, 10)
        self.create_subscription(PathMsg, '/teacher/plan', self.on_teacher_route, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(PersonArray, '/team/ground_truth', self.on_people, 10)
        # Only the stamp is read, from the serialized message: the map is large.
        self.terrain_map_time = math.nan
        self.terrain_map_stamps, self.terrain_map_received = [], []
        self.create_subscription(GridMap, '/terrain/grid_map', self.on_terrain_map, 10,
                                 raw=True)
        # Lockstep (ADR 0024): the row is written on the coordinator's tick, after the
        # step's command, from the step's observation; without it, as each arrives.
        self.lockstep = Participant(self) if lockstep(self) else None
        if self.lockstep:
            self.lockstep.needs_odometry()  # its step's, before a stage
        self.latest = None
        if self.lockstep:
            self.lockstep.on('record', self.on_record)
            self.lockstep.start()

    def on_cmd(self, msg: Twist):
        self.cmd = (msg.linear.x, msg.angular.z)

    def on_teacher_cmd(self, msg: Twist):
        self.teacher_cmd = (msg.linear.x, msg.angular.z)

    def on_filter(self, msg: SafetyFilter):
        self.cmd_raw = (msg.raw_linear, msg.raw_angular)
        self.filter_cause = msg.cause

    def on_speed_limit(self, msg: SpeedLimit):
        self.speed_limit = msg.speed_limit

    def on_plan(self, msg: Plan):
        self.plan = plan_row(msg)

    def on_teacher_plan(self, msg: Plan):
        self.teacher_plan = plan_row(msg)

    def on_route(self, msg: PathMsg):
        self.route = resampled_route(msg)

    def on_teacher_route(self, msg: PathMsg):
        self.teacher_route = resampled_route(msg)

    def on_odom(self, msg: Odometry):
        self.odom = msg
        if self.lockstep:
            self.lockstep.saw_odometry(msg.header.stamp)

    def on_status(self, msg: EpisodeStatus):
        self.status = msg

    def on_event(self, msg: TeamEvent):
        self.event = msg

    def on_people(self, msg: PersonArray):
        self.people = {p.id: (p.position.x, p.position.y, p.position.z) for p in msg.people}
        self.states = {p.id: p.state for p in msg.people}
        if self.people_ids is None:
            self.people_ids = sorted(self.people)

    def on_terrain_map(self, raw: bytes):
        stamp = stamp_of(raw)
        self.terrain_map_time = stamp
        self.terrain_map_stamps.append(stamp)
        self.terrain_map_received.append(self.get_clock().now().nanoseconds * 1e-9)

    def on_observation(self, msg: Observation):
        if self.lockstep:
            self.latest = msg
            return
        self.add_row(msg)

    def on_record(self):
        if self.latest is not None:
            self.add_row(self.latest)
            self.latest = None

    def add_row(self, msg: Observation):
        if self.odom is None:
            pose, twist = (math.nan,) * 6, NAN2
        else:
            p = self.odom.pose.pose
            pose = (p.position.x, p.position.y, p.position.z, *euler(p.orientation))
            t = self.odom.twist.twist
            twist = (t.linear.x, t.angular.z)
        people, states = None, None
        if self.people is not None:
            people = [self.people.get(i, (math.nan,) * 3) for i in self.people_ids]
            states = [self.states.get(i, 0) for i in self.people_ids]
        self.rows.append({
            'time': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            'vector': vector.from_message(msg),
            'linear_velocity': msg.linear_velocity,
            'angular_velocity': msg.angular_velocity,
            'roll': msg.roll,
            'pitch': msg.pitch,
            'leader': (msg.leader_x, msg.leader_y),
            'member_ids': [m.id for m in msg.members],
            'member_detected': [m.detected for m in msg.members],
            'member_zone': [m.zone for m in msg.members],
            'member_xy': [(m.x, m.y) for m in msg.members],
            'terrain_cost': np.asarray(msg.terrain_cost, dtype=np.uint8),
            'terrain_seen': np.asarray(msg.terrain_seen, dtype=np.float32),
            'leader_path': padded_path(msg),
            'leader_path_length': len(msg.leader_path_x),
            'cmd': self.cmd,
            'cmd_raw': self.cmd_raw,
            'filter_cause': self.filter_cause,
            'teacher_cmd': self.teacher_cmd,
            'speed_limit': self.speed_limit,
            'terrain_map_time': self.terrain_map_time,
            'plan': self.plan,
            'teacher_plan': self.teacher_plan,
            'route': self.route[0],
            'route_length': self.route[1],
            'route_time': self.route[2],
            'teacher_route': self.teacher_route[0],
            'teacher_route_length': self.teacher_route[1],
            'teacher_route_time': self.teacher_route[2],
            'robot_pose': pose,
            'robot_twist': twist,
            'people_xyz': people,
            'people_state': states,
        })

    def save(self) -> Path | None:
        if not self.rows:
            self.get_logger().warn('no observations recorded; nothing saved')
            return None
        n_people = len(self.people_ids or [])
        for row in self.rows:
            if row['people_xyz'] is None:
                row['people_xyz'] = [(math.nan,) * 3] * n_people
                row['people_state'] = [0] * n_people
        arrays = {key: np.asarray([row[key] for row in self.rows])
                  for key in self.rows[0] if key != 'member_ids'}
        arrays['member_ids'] = np.asarray(self.rows[0]['member_ids'], dtype=np.int64)
        arrays['people_ids'] = np.asarray(self.people_ids or [], dtype=np.int64)
        arrays['people_xyz'] = arrays['people_xyz'].reshape(len(self.rows), n_people, 3)
        arrays['filter_cause'] = arrays['filter_cause'].astype(np.uint8)
        arrays['people_state'] = arrays['people_state'].astype(np.uint8).reshape(
            len(self.rows), n_people)
        arrays['terrain_map_stamps'] = np.asarray(self.terrain_map_stamps, dtype=np.float64)
        arrays['terrain_map_received'] = np.asarray(self.terrain_map_received,
                                                    dtype=np.float64)
        arrays['plan_columns'] = np.asarray(PLAN_COLUMNS)
        arrays['vector_version'] = np.asarray(vector.VERSION)
        status = self.status
        started = status is not None and status.status != EpisodeStatus.STATUS_WAITING
        arrays['episode_start'] = np.asarray(status.start_time if started else -1.0)
        arrays['end'] = np.asarray(status.end if status is not None else 0, dtype=np.uint8)
        arrays['end_detail'] = np.asarray(status.detail if status is not None else '')
        arrays['failure'] = np.asarray(bool(status is not None and status.failure))
        event = self.event
        arrays['scenario'] = np.asarray(event.scenario if event else '')
        arrays['seed'] = np.asarray(event.seed if event else -1, dtype=np.int64)
        arrays['event_status'] = np.asarray(event.status if event else 0, dtype=np.uint8)
        arrays['event_start_time'] = np.asarray(event.start_time if event else -1.0)
        arrays['event_person_ids'] = np.asarray(
            list(event.person_ids) if event else [], dtype=np.int64)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        path = self.output_dir / f'{self.name}.npz'
        # Write under another name and rename when complete, so that a save cut short
        # never leaves a file that looks whole.
        partial = self.output_dir / f'{self.name}.partial.npz'
        np.savez_compressed(partial, **arrays)
        os.replace(partial, path)
        self.get_logger().info(f'saved {len(self.rows)} rows to {path}')
        return path


def main():
    rclpy.init()
    node = RecorderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C or the launch system stopping the node
    except RuntimeError:
        # rclpy can fail to take a message when SIGINT shuts its context down mid-spin;
        # the recording is still saved below. Anything else is a real error.
        if rclpy.ok():
            raise
    finally:
        # A second Ctrl-C, or the launch system passing one on, must not cut the save.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
