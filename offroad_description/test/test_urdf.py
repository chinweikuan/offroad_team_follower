"""Check the robot description without a simulator.

Guards known issue #6 of ros2_offroad_follower: base_footprint must be on the ground,
below base_link, so that heights measured in odom start at the ground.
"""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import xacro

URDF_DIR = Path(__file__).resolve().parent.parent / 'urdf'


def expand(name: str) -> ET.Element:
    return ET.fromstring(xacro.process_file(str(URDF_DIR / name)).toxml())


@pytest.fixture(scope='module')
def sim():
    return expand('go2_sim.urdf.xacro')


@pytest.fixture(scope='module')
def hardware():
    return expand('go2.urdf.xacro')


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def link_poses(robot: ET.Element) -> dict:
    """Pose (rotation, position) of every link in the root link's frame."""
    joints = {j.find('child').get('link'): j for j in robot.iter('joint')}
    poses = {}

    def pose(link):
        if link not in poses:
            joint = joints.get(link)
            if joint is None:
                poses[link] = (np.eye(3), np.zeros(3))
            else:
                parent_r, parent_p = pose(joint.find('parent').get('link'))
                origin = joint.find('origin')
                xyz = np.array([float(v) for v in origin.get('xyz', '0 0 0').split()])
                rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()]
                poses[link] = (parent_r @ rpy_matrix(*rpy), parent_p + parent_r @ xyz)
        return poses[link]

    for link in robot.iter('link'):
        pose(link.get('name'))
    return poses


@pytest.mark.parametrize('robot', ['sim', 'hardware'])
def test_base_footprint_is_the_only_root(robot, request):
    urdf = request.getfixturevalue(robot)
    children = {j.find('child').get('link') for j in urdf.iter('joint')}
    roots = [link.get('name') for link in urdf.iter('link') if link.get('name') not in children]
    assert roots == ['base_footprint']


@pytest.mark.parametrize('robot', ['sim', 'hardware'])
def test_base_link_is_above_base_footprint(robot, request):
    rotation, position = link_poses(request.getfixturevalue(robot))['base_link']
    assert np.allclose(rotation, np.eye(3))
    assert position == pytest.approx([0.0, 0.0, 0.45])


def test_drive_wheels_and_casters_touch_the_ground(sim):
    """The lowest point of every contact (cylinder wheel or sphere caster) is at z = 0."""
    poses = link_poses(sim)
    contacts = 0
    for link in sim.iter('link'):
        if not link.get('name').startswith(('drive_wheel_', 'caster_')):
            continue
        geometry = link.find('collision/geometry')
        rotation, position = poses[link.get('name')]
        if geometry.find('sphere') is not None:
            bottom = position[2] - float(geometry.find('sphere').get('radius'))
        elif geometry.find('cylinder') is not None:
            radius = float(geometry.find('cylinder').get('radius'))
            length = float(geometry.find('cylinder').get('length'))
            axis = rotation[:, 2]
            # Lowest point of a cylinder: its rim, plus the cap if the axis is tilted.
            bottom = (position[2] - radius * math.sqrt(max(0.0, 1 - axis[2] ** 2))
                      - length / 2 * abs(axis[2]))
        else:
            pytest.fail(f'unexpected contact geometry in {link.get("name")}')
        contacts += 1
        assert bottom == pytest.approx(0.0, abs=1e-6), link.get('name')
    assert contacts == 4


def test_sensor_frames_exist(sim):
    links = {link.get('name') for link in sim.iter('link')}
    frames = [s.findtext('gz_frame_id') for s in sim.iter('sensor')]
    assert len(frames) == 4
    for frame in frames:
        assert frame in links


def test_hardware_model_has_no_simulator_parts(hardware):
    assert hardware.find('gazebo') is None
    legs = [j for j in hardware.iter('joint') if j.get('name').endswith(('_thigh_joint', '_calf_joint'))]
    assert len(legs) == 8
    assert all(j.get('type') == 'revolute' for j in legs)
