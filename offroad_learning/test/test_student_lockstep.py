"""The student node in lockstep (ADR 0024): it reads /odom, so it must wait for the
step's; a participant that does not say so does not start."""

import os

import rclpy

from offroad_learning.student_node import StudentNode


def test_the_student_starts_in_lockstep():
    os.environ['ROS_DOMAIN_ID'] = '88'
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true', '-p', 'lockstep:=true',
                     '-p', 'oracle:=true'])     # oracle: no network, no checkpoint
    try:
        node = StudentNode()
        assert node.lockstep is not None
        node.destroy_node()
    finally:
        rclpy.try_shutdown()
