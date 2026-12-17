"""Builds the student's observation (offroad_msgs/Observation) at a fixed rate.

Inputs:
    /odom                          the robot's true pose and velocity (ADR 0006)
    /team/ground_truth             true positions; only the leader's is read, as the beacon
    /team/detections               the team members the robot detects (ADR 0009)
    /observation_costmap/costmap_raw   terrain costs without inflation (ADR 0010)
    /terrain/grid_map              which ground the robot has seen
    /episode/status                when the episode starts, for the leader's path

The pose only places the terrain grid and turns the leader's position into a relative
one; the observation itself holds only relative and local information. Nothing is
published until every input has arrived once. The leader's path (leader_path.py) starts
when the episode does, as the baseline's; before that it is empty.
"""

import math

import numpy as np
import rclpy
from grid_map_msgs.msg import GridMap
from nav2_msgs.msg import Costmap as CostmapMsg
from nav_msgs.msg import Odometry
from offroad_lockstep.participant import Participant, every, lockstep
from offroad_msgs.msg import (
    EpisodeStatus, MemberObservation, Observation, PersonArray, PersonDetectionArray,
)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from offroad_observation.leader_path import LeaderPath
from offroad_observation.terrain_grid import Costmap, ObservedMask, terrain_channels


def euler(q) -> tuple[float, float, float]:
    """Roll, pitch and yaw of a quaternion (ZYX order)."""
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def costmap_from_message(msg: CostmapMsg) -> Costmap:
    meta = msg.metadata
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(meta.size_y, meta.size_x)
    return Costmap(data, meta.origin.position.x, meta.origin.position.y, meta.resolution)


def observed_from_message(msg: GridMap, layer: str = 'elevation') -> ObservedMask | None:
    """Seen cells of a grid map message; None if it lacks the layer or is not at the
    default start index."""
    if layer not in msg.layers or msg.outer_start_index or msg.inner_start_index:
        return None
    array = msg.data[msg.layers.index(layer)]
    columns, rows = array.layout.dim[0].size, array.layout.dim[1].size
    # Column-major: each column of `rows` values in turn.
    values = np.asarray(array.data, dtype=np.float32).reshape(columns, rows).T
    position = msg.info.pose.position
    return ObservedMask(~np.isnan(values), position.x, position.y, msg.info.resolution)


class BuilderNode(Node):
    def __init__(self):
        super().__init__('observation_builder')
        self.world_frame = self.declare_parameter('world_frame', 'odom').value
        self.robot_frame = self.declare_parameter('robot_frame', 'base_footprint').value
        self.leader_id = self.declare_parameter('leader_id', 0).value
        self.member_ids = list(self.declare_parameter('member_ids', [1, 2, 3]).value)
        rate = self.declare_parameter('rate', 10.0).value
        if rate <= 0.0 or self.leader_id in self.member_ids:
            raise ValueError('rate must be positive and the leader not a member')

        self.odom = None
        self.leader = None
        self.detections = None
        self.costmap = None
        self.observed = None
        self.episode_start = None  # the running episode's start time
        self.leader_path = LeaderPath()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(EpisodeStatus, '/episode/status', self.on_status, latched)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(PersonArray, '/team/ground_truth', self.on_people, 10)
        self.create_subscription(
            PersonDetectionArray, '/team/detections', self.on_detections, 10)
        self.create_subscription(
            CostmapMsg, '/observation_costmap/costmap_raw', self.on_costmap, 1)
        self.create_subscription(GridMap, '/terrain/grid_map', self.on_grid_map, 1)
        self.publisher = self.create_publisher(Observation, '/observation', 10)
        # Lockstep (ADR 0024): the coordinator's ticks instead of the timer.
        self.lockstep = Participant(self) if lockstep(self) else None
        if self.lockstep:
            self.lockstep.needs_odometry()  # its step's, before a stage
        every(self, 1.0 / rate, self.on_timer, 'observe', self.lockstep)
        if self.lockstep:
            self.lockstep.output(self.publisher)
            self.lockstep.start()

    def on_status(self, msg: EpisodeStatus):
        if msg.status != EpisodeStatus.STATUS_RUNNING:
            return
        if msg.start_time != self.episode_start:
            self.episode_start = msg.start_time
            self.leader_path.reset()

    def on_odom(self, msg: Odometry):
        self.odom = msg
        if self.lockstep:
            self.lockstep.saw_odometry(msg.header.stamp)

    def on_people(self, msg: PersonArray):
        if msg.header.frame_id != self.world_frame:
            self.get_logger().warn(
                f'people in frame {msg.header.frame_id}, expected {self.world_frame}',
                throttle_duration_sec=5.0)
            return
        self.leader = next((p.position for p in msg.people if p.id == self.leader_id), None)

    def on_detections(self, msg: PersonDetectionArray):
        self.detections = {d.id: d for d in msg.detections}

    def on_costmap(self, msg: CostmapMsg):
        if msg.header.frame_id != self.world_frame:
            self.get_logger().warn(
                f'costmap in frame {msg.header.frame_id}, expected {self.world_frame}',
                throttle_duration_sec=5.0)
            return
        self.costmap = costmap_from_message(msg)

    def on_grid_map(self, msg: GridMap):
        observed = observed_from_message(msg)
        if observed is None or msg.header.frame_id != self.world_frame:
            self.get_logger().warn('unusable terrain map; ignored', throttle_duration_sec=5.0)
            return
        self.observed = observed

    def on_timer(self):
        missing = [name for name in ('odom', 'leader', 'detections', 'costmap', 'observed')
                   if getattr(self, name) is None]
        if missing:
            self.get_logger().info(
                f'waiting for {", ".join(missing)}', throttle_duration_sec=5.0)
            return
        self.publisher.publish(self.build())

    def build(self) -> Observation:
        pose = self.odom.pose.pose
        roll, pitch, yaw = euler(pose.orientation)
        x, y = pose.position.x, pose.position.y
        c, s = math.cos(yaw), math.sin(yaw)

        def relative(px, py):
            dx, dy = px - x, py - y
            return c * dx + s * dy, -s * dx + c * dy

        obs = Observation()
        obs.header.stamp = self.get_clock().now().to_msg()
        obs.header.frame_id = self.robot_frame
        obs.linear_velocity = float(self.odom.twist.twist.linear.x)
        obs.angular_velocity = float(self.odom.twist.twist.angular.z)
        obs.roll, obs.pitch = float(roll), float(pitch)
        obs.leader_x, obs.leader_y = (float(v) for v in relative(self.leader.x, self.leader.y))
        for member_id in self.member_ids:
            slot = MemberObservation(id=member_id)
            detection = self.detections.get(member_id)
            if detection is not None:
                slot.detected, slot.zone = True, detection.zone
                slot.x, slot.y = detection.x, detection.y
            obs.members.append(slot)
        cost, seen = terrain_channels(self.costmap, self.observed, x, y, yaw)
        obs.terrain_cost = cost.reshape(-1).tolist()
        obs.terrain_seen = seen.reshape(-1).tolist()
        if self.episode_start is not None:
            # The detections into the pose's frame, with the pose now, as the leader.
            members = {d.id: (x + c * d.x - s * d.y, y + s * d.x + c * d.y)
                       for d in self.detections.values() if d.id != self.leader_id}
            path = self.leader_path.update(
                (x, y, yaw), (self.leader.x, self.leader.y), members)
            obs.leader_path_x = path[:, 0].astype(float).tolist()
            obs.leader_path_y = path[:, 1].astype(float).tolist()
        return obs


def main():
    rclpy.init()
    node = BuilderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C or the launch system stopping the node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
