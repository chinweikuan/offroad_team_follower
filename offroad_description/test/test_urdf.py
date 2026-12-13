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


def expand(name: str, **args) -> ET.Element:
    return ET.fromstring(xacro.process_file(str(URDF_DIR / name), mappings=args).toxml())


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


def test_four_drive_wheels_at_the_corners_touch_the_ground(sim):
    """One wheel at each corner, and the lowest point of every wheel is at z = 0."""
    poses = link_poses(sim)
    corners = set()
    for link in sim.iter('link'):
        if not link.get('name').startswith('drive_wheel_'):
            continue
        cylinder = link.find('collision/geometry/cylinder')
        assert cylinder is not None, link.get('name')
        rotation, position = poses[link.get('name')]
        radius, length = float(cylinder.get('radius')), float(cylinder.get('length'))
        axis = rotation[:, 2]
        # Lowest point of a cylinder: its rim, plus the cap if the axis is tilted.
        bottom = (position[2] - radius * math.sqrt(max(0.0, 1 - axis[2] ** 2))
                  - length / 2 * abs(axis[2]))
        assert bottom == pytest.approx(0.0, abs=1e-6), link.get('name')
        corners.add((bool(position[0] > 0), bool(position[1] > 0)))
    assert corners == {(True, True), (True, False), (False, True), (False, False)}


def test_every_wheel_steers_about_z_at_its_center(sim):
    """Four-wheel steering (ADR 0020): each wheel hangs from a revolute joint about the
    body's z axis at the wheel's center, and SwerveDrive drives those joints and wheels at
    the corners where they are."""
    joints = {j.get('name'): j for j in sim.iter('joint')}
    poses = link_poses(sim)
    plugin = next(p for p in sim.iter('plugin')
                  if p.get('name') == 'offroad_description::SwerveDrive')
    corners = plugin.findall('corner')
    assert len(corners) == 4
    for corner in corners:
        steer, wheel = joints[corner.get('steer')], joints[corner.get('wheel')]
        assert steer.get('type') == 'revolute'
        assert steer.find('parent').get('link') == 'base_link'
        assert [float(v) for v in steer.find('axis').get('xyz').split()] == [0, 0, 1]
        assert wheel.find('parent').get('link') == steer.find('child').get('link')
        assert [float(v) for v in wheel.find('origin').get('xyz').split()] == [0, 0, 0]
        center = poses[wheel.find('child').get('link')][1]
        base = poses['base_link'][1]
        assert center[0] - base[0] == pytest.approx(float(corner.get('x')))
        assert center[1] - base[1] == pytest.approx(float(corner.get('y')))
    assert not any(p.get('name') == 'gz::sim::systems::DiffDrive' for p in sim.iter('plugin'))


def test_only_wheels_can_touch_flat_ground(sim):
    """Every other collision is clearly above the ground, so the wheels carry the weight."""
    poses = link_poses(sim)
    for link in sim.iter('link'):
        if link.find('collision') is None or link.get('name').startswith('drive_wheel_'):
            continue
        assert poses[link.get('name')][1][2] > 0.3, link.get('name')


def sensor_frames(robot: ET.Element) -> dict:
    return {s.get('name'): s.findtext('gz_frame_id') for s in robot.iter('sensor')}


def test_only_the_terrain_camera_and_imu_by_default(sim):
    """People are detected geometrically, so nothing else is rendered (ADR 0009)."""
    assert set(sensor_frames(sim)) == {'terrain_camera', 'imu'}


def test_extra_sensors_add_the_lidar_and_rgbd_camera():
    extra = expand('go2_sim.urdf.xacro', extra_sensors='true')
    assert set(sensor_frames(extra)) == {'terrain_camera', 'imu', 'lidar', 'rgbd_camera'}


@pytest.mark.parametrize('extra_sensors', ['false', 'true'])
def test_sensor_frames_exist(extra_sensors):
    robot = expand('go2_sim.urdf.xacro', extra_sensors=extra_sensors)
    links = {link.get('name') for link in robot.iter('link')}
    for sensor, frame in sensor_frames(robot).items():
        assert frame in links, sensor


def test_hardware_model_has_no_simulator_parts(hardware):
    assert hardware.find('gazebo') is None
    legs = [j for j in hardware.iter('joint') if j.get('name').endswith(('_thigh_joint', '_calf_joint'))]
    assert len(legs) == 8
    assert all(j.get('type') == 'revolute' for j in legs)


def mass_and_center(robot: ET.Element) -> tuple[float, np.ndarray]:
    """Total mass and center of mass in the root link's frame."""
    poses = link_poses(robot)
    total, moment = 0.0, np.zeros(3)
    for link in robot.iter('link'):
        inertial = link.find('inertial')
        if inertial is None:
            continue
        mass = float(inertial.find('mass').get('value'))
        origin = inertial.find('origin')
        xyz = np.array([float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None
                                           else '0 0 0').split()])
        rotation, position = poses[link.get('name')]
        total += mass
        moment += mass * (position + rotation @ xyz)
    return total, moment / total


def test_body_mass_is_the_hardware_model_mass(hardware):
    """go2_constants.xacro's body_mass sizes the stand-in's ballast."""
    assert mass_and_center(hardware)[0] == pytest.approx(18.012)


def test_the_ballast_keeps_the_total_mass(sim, hardware):
    """The body's mass as on hardware; the wheels and their steering links come on top."""
    wheels = sum(float(link.find('inertial/mass').get('value')) for link in sim.iter('link')
                 if link.get('name').startswith(('drive_wheel_', 'steer_')))
    assert mass_and_center(sim)[0] == pytest.approx(mass_and_center(hardware)[0] + wheels)


def test_center_of_mass_is_low_enough_for_40_degrees(sim):
    """Tipping, and sliding sideways, start where half the track or wheelbase over the
    height of the center of mass equals the slope's tangent (ADR 0016). Go2 is rated for
    40 degrees; 0.95 leaves room for accelerating on it."""
    _, center = mass_and_center(sim)
    poses = link_poses(sim)
    wheels = np.array([poses[link.get('name')][1] for link in sim.iter('link')
                       if link.get('name').startswith('drive_wheel_')])
    half_track = np.abs(wheels[:, 1]).min() - abs(center[1])
    half_wheelbase = np.abs(wheels[:, 0]).min() - abs(center[0])
    assert min(half_track, half_wheelbase) / center[2] >= 0.95
    assert center[2] == pytest.approx(0.22, abs=0.005)
