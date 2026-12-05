"""Records one episode at the observation rate and saves it as a .npz file on shutdown.

Each observation on /observation adds one row with what was latest at that moment:

    time            s, the observation's stamp
    vector          the policy input (vector.py), with vector_version
    linear_velocity, angular_velocity, roll, pitch, leader (x, y),
    member_detected, member_zone, member_xy, terrain_cost, terrain_seen
                    the observation's fields; members in slot order (member_ids)
    cmd             (linear, angular) of the latest /cmd_vel, NaN before the first.
                    The response to row k usually arrives after it, in row k + 1.
    robot_pose      true (x, y, z, roll, pitch, yaw) from /odom, for the metrics
    robot_twist     true (linear, angular) velocity
    people_ids, people_xyz
                    true positions from /team/ground_truth, NaN before the first

Rows are written in memory and saved once, when the node shuts down. One run of the
node is one episode.
"""

import math
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from offroad_msgs.msg import Observation, PersonArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from offroad_observation import vector
from offroad_observation.builder_node import euler

NAN2 = (math.nan, math.nan)


class RecorderNode(Node):
    def __init__(self):
        super().__init__('episode_recorder')
        self.output_dir = Path(self.declare_parameter('output_dir', '/tmp/offroad_episodes').value)
        self.name = self.declare_parameter('episode', '').value or datetime.now().strftime(
            'episode_%Y%m%d_%H%M%S')
        self.cmd = NAN2
        self.odom = None
        self.people = None  # {id: (x, y, z)}
        self.people_ids = None  # fixed by the first message
        self.rows = []
        self.create_subscription(Observation, '/observation', self.on_observation, 50)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(PersonArray, '/team/ground_truth', self.on_people, 10)

    def on_cmd(self, msg: Twist):
        self.cmd = (msg.linear.x, msg.angular.z)

    def on_odom(self, msg: Odometry):
        self.odom = msg

    def on_people(self, msg: PersonArray):
        self.people = {p.id: (p.position.x, p.position.y, p.position.z) for p in msg.people}
        if self.people_ids is None:
            self.people_ids = sorted(self.people)

    def on_observation(self, msg: Observation):
        if self.odom is None:
            pose, twist = (math.nan,) * 6, NAN2
        else:
            p = self.odom.pose.pose
            pose = (p.position.x, p.position.y, p.position.z, *euler(p.orientation))
            t = self.odom.twist.twist
            twist = (t.linear.x, t.angular.z)
        people = None
        if self.people is not None:
            people = [self.people.get(i, (math.nan,) * 3) for i in self.people_ids]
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
            'cmd': self.cmd,
            'robot_pose': pose,
            'robot_twist': twist,
            'people_xyz': people,
        })

    def save(self) -> Path | None:
        if not self.rows:
            self.get_logger().warn('no observations recorded; nothing saved')
            return None
        n_people = len(self.people_ids or [])
        for row in self.rows:
            if row['people_xyz'] is None:
                row['people_xyz'] = [(math.nan,) * 3] * n_people
        arrays = {key: np.asarray([row[key] for row in self.rows])
                  for key in self.rows[0] if key != 'member_ids'}
        arrays['member_ids'] = np.asarray(self.rows[0]['member_ids'], dtype=np.int64)
        arrays['people_ids'] = np.asarray(self.people_ids or [], dtype=np.int64)
        arrays['people_xyz'] = arrays['people_xyz'].reshape(len(self.rows), n_people, 3)
        arrays['vector_version'] = np.asarray(vector.VERSION)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        path = self.output_dir / f'{self.name}.npz'
        np.savez_compressed(path, **arrays)
        self.get_logger().info(f'saved {len(self.rows)} rows to {path}')
        return path


def main():
    rclpy.init()
    node = RecorderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C or the launch system stopping the node
    finally:
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
