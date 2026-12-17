"""ROS node around the geometric people detector (ADR 0009).

Reads the true positions of all people (/team/ground_truth, offroad_msgs/PersonArray)
and the robot's pose from TF, and publishes the people the robot detects
(/team/detections, offroad_msgs/PersonDetectionArray) at a fixed rate. An empty list is
published too, so consumers can tell "nobody seen" from "no detector".

The world frame must be the frame of the true positions and of the terrain: odom, which
is the world frame in the simulation (ADR 0006).
"""

import collections
import math

import numpy as np
import rclpy
from offroad_lockstep.participant import Participant, every, lockstep, odom_time
from offroad_msgs.msg import PersonArray, PersonDetection, PersonDetectionArray
from offroad_worlds.dem import DEFAULT
from offroad_worlds.generate import make_terrain
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from offroad_perception.detector import Detector, DetectorParams, Person, Pose


class DetectorNode(Node):
    def __init__(self):
        super().__init__('people_detector')
        defaults = DetectorParams()
        self.world_frame = self.declare_parameter('world_frame', 'odom').value
        self.robot_frame = self.declare_parameter('robot_frame', 'base_footprint').value
        # The front camera's frame; the near zone uses the same origin.
        self.sensor_frame = self.declare_parameter('sensor_frame', 'camera_link').value
        terrain = self.declare_parameter('terrain', DEFAULT).value
        seed = self.declare_parameter('seed', 0).value  # synthetic terrain only
        rate = self.declare_parameter('rate', 10.0).value
        delay_steps = self.declare_parameter('delay_steps', 0).value
        random_seed = self.declare_parameter('random_seed', -1).value
        params = DetectorParams(
            near_range=self.declare_parameter('near_range', defaults.near_range).value,
            far_range=self.declare_parameter('far_range', defaults.far_range).value,
            far_fov=math.radians(self.declare_parameter(
                'far_fov_deg', math.degrees(defaults.far_fov)).value),
            person_radius=self.declare_parameter(
                'person_radius', defaults.person_radius).value,
            person_height=self.declare_parameter(
                'person_height', defaults.person_height).value,
            far_range_error=self.declare_parameter(
                'far_range_error', defaults.far_range_error).value,
            far_bearing_error=self.declare_parameter(
                'far_bearing_error', defaults.far_bearing_error).value,
            near_position_error=self.declare_parameter(
                'near_position_error', defaults.near_position_error).value,
            miss_rate=self.declare_parameter('miss_rate', defaults.miss_rate).value,
        )
        if rate <= 0.0 or delay_steps < 0:
            raise ValueError('rate must be positive and delay_steps not negative')
        # The mesh spacing does not change the height function, so any value works.
        self.detector = Detector(
            make_terrain(terrain, 0.3125, seed), params,
            np.random.default_rng(None if random_seed < 0 else random_seed))
        # Results wait delay_steps periods before they are published.
        self.pending = collections.deque(maxlen=delay_steps + 1)

        self.people = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PersonArray, '/team/ground_truth', self.on_people, 10)
        self.publisher = self.create_publisher(PersonDetectionArray, '/team/detections', 10)
        # Lockstep (ADR 0024): the coordinator's ticks instead of the timer.
        self.lockstep = Participant(self) if lockstep(self) else None
        if self.lockstep:
            # The robot and its camera at the step's odometry time, not the latest to
            # arrive: that was now and then the step before's, and at the start the
            # camera's static transform was missing now and then (2026-12-17).
            self.lockstep.needs_transform(
                self.tf_buffer, self.world_frame, self.robot_frame, self.sensor_frame)
        every(self, 1.0 / rate, self.on_timer, 'detect', self.lockstep)
        if self.lockstep:
            self.lockstep.output(self.publisher)
            self.lockstep.start()
        self.get_logger().info(
            f'terrain {terrain}; near {params.near_range} m all around, far '
            f'{params.far_range} m within {math.degrees(params.far_fov):.0f} deg; '
            f'delay {delay_steps} steps')

    def on_people(self, msg: PersonArray):
        if msg.header.frame_id != self.world_frame:
            self.get_logger().warn(
                f'people in frame {msg.header.frame_id}, expected {self.world_frame}; '
                'ignored', throttle_duration_sec=5.0)
            return
        self.people = [Person(p.id, p.position.x, p.position.y, p.position.z)
                       for p in msg.people]

    def on_timer(self):
        looked_up = self.lookup_pose()
        if looked_up is None or self.people is None:
            return
        pose, stamp = looked_up
        out = PersonDetectionArray()
        # The time of the pose the detections were computed from, not now: consumers
        # place them in the world with the pose at this time, and the latest pose in TF
        # may be older than now. With the newer pose, a robot turning at 0.36 rad/s put
        # someone standing 4.8 m away 0.27 m off (phase 2.d).
        out.header.stamp = stamp
        out.header.frame_id = self.robot_frame
        out.detections = [
            PersonDetection(id=d.id, zone=d.zone, x=float(d.x), y=float(d.y))
            for d in self.detector.detect(pose, self.people)]
        # A delayed result keeps the time it was taken, as a real detector stamps the
        # image it ran on.
        self.pending.append(out)
        if len(self.pending) == self.pending.maxlen:
            self.publisher.publish(self.pending.popleft())

    def lookup_pose(self):
        """The latest pose in TF, and its time; in lockstep, the pose at the step's
        odometry time."""
        when = Time()
        if self.lockstep:
            when = odom_time(Time.from_msg(self.lockstep.stamp).nanoseconds)
        try:
            stamped = self.tf_buffer.lookup_transform(
                self.world_frame, self.robot_frame, when)
            sensor = self.tf_buffer.lookup_transform(
                self.world_frame, self.sensor_frame,
                Time.from_msg(stamped.header.stamp)).transform
        except TransformException as error:
            self.get_logger().warn(f'no pose: {error}', throttle_duration_sec=5.0)
            return None
        robot = stamped.transform
        q = robot.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        t = sensor.translation
        return (Pose(robot.translation.x, robot.translation.y, yaw, t.x, t.y, t.z),
                stamped.header.stamp)


def main():
    rclpy.init()
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
