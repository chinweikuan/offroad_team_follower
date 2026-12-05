"""The detector node on the real terrain, without a simulator.

Static transforms put the robot at the origin of the default DEM facing +x, with the
camera 0.5 m above the ground. The test publishes true positions and checks that the
node reports what the library computes for the same inputs, in the robot's frame.
"""

import math
import time
import unittest

import launch_testing
import pytest
import rclpy
from launch import LaunchDescription
from launch_ros.actions import Node
from offroad_msgs.msg import Person as PersonMsg
from offroad_msgs.msg import PersonArray, PersonDetection, PersonDetectionArray
from offroad_worlds.dem import DemTerrain

from offroad_perception.detector import Detector, Person, Pose

SENSOR_HEIGHT = 0.5
YAW = math.pi / 6  # facing 30 degrees left of +x, so the frame change is tested


@pytest.mark.launch_test
def generate_test_description():
    ground = float(DemTerrain().height(0.0, 0.0))
    tf = 'tf2_ros', 'static_transform_publisher'
    return LaunchDescription([
        Node(package=tf[0], executable=tf[1], arguments=[
            '--frame-id', 'odom', '--child-frame-id', 'base_footprint',
            '--z', str(ground), '--yaw', str(YAW)]),
        Node(package=tf[0], executable=tf[1], arguments=[
            '--frame-id', 'base_footprint', '--child-frame-id', 'camera_link',
            '--z', str(SENSOR_HEIGHT)]),
        Node(package='offroad_perception', executable='people_detector',
             parameters=[{'use_sim_time': False}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestDetectorNode(unittest.TestCase):

    def test_reports_what_the_library_computes(self):
        terrain = DemTerrain()
        ground = float(terrain.height(0.0, 0.0))
        # One person beside the robot, one far ahead, one behind beyond the near zone.
        places = {1: (0.0, 2.0), 2: (12.0 * math.cos(YAW), 12.0 * math.sin(YAW)),
                  3: (-6.0, 0.0)}
        people = [Person(i, x, y, float(terrain.height(x, y))) for i, (x, y) in places.items()]
        expected = {d.id: d for d in Detector(terrain).detect(
            Pose(0.0, 0.0, YAW, 0.0, 0.0, ground + SENSOR_HEIGHT), people)}
        self.assertIn(1, expected, 'a person 2 m away must be in the near zone')
        self.assertNotIn(3, expected, 'a person 6 m behind is in no zone')

        rclpy.init()
        try:
            node = rclpy.create_node('test_detector_node')
            publisher = node.create_publisher(PersonArray, '/team/ground_truth', 10)
            received = []
            node.create_subscription(
                PersonDetectionArray, '/team/detections', received.append, 10)
            msg = PersonArray()
            msg.header.frame_id = 'odom'
            for p in people:
                person = PersonMsg(id=p.id)
                person.position.x, person.position.y, person.position.z = p.x, p.y, p.z
                msg.people.append(person)
            end = time.monotonic() + 30.0
            while time.monotonic() < end and not any(r.detections for r in received):
                publisher.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            rclpy.shutdown()

        result = next((r for r in received if r.detections), None)
        self.assertIsNotNone(result, 'no detections within 30 s')
        self.assertEqual(result.header.frame_id, 'base_footprint')
        found = {d.id: d for d in result.detections}
        self.assertEqual(set(found), set(expected))
        for i, d in found.items():
            self.assertEqual(d.zone, expected[i].zone)
            self.assertAlmostEqual(d.x, expected[i].x, places=4)
            self.assertAlmostEqual(d.y, expected[i].y, places=4)
        self.assertEqual(found[1].zone, PersonDetection.ZONE_NEAR)
        # Person 1 is 2 m along +y, 60 degrees left of the robot's heading.
        self.assertAlmostEqual(found[1].x, 2.0 * math.sin(YAW), places=4)
        self.assertAlmostEqual(found[1].y, 2.0 * math.cos(YAW), places=4)
