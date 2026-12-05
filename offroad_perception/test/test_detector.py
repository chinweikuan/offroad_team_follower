"""The geometric people detector (ADR 0009), without ROS."""

import math

import numpy as np
import pytest

from offroad_perception.detector import (
    FAR, NEAR, Detector, DetectorParams, Person, Pose, validate, wrap,
)

SENSOR_HEIGHT = 0.5  # m, about the front camera's height on the robot


class Flat:
    def height(self, x, y):
        return np.zeros(np.shape(x))


class Ridge:
    """Flat ground with a ridge across x = 5 m, `height` high and 1 m wide."""

    def __init__(self, height):
        self.ridge = height

    def height(self, x, y):
        return np.where(np.abs(np.asarray(x) - 5.0) < 0.5, self.ridge, 0.0)


class Slope:
    """A plane rising along x."""

    def __init__(self, degrees):
        self.gradient = math.tan(math.radians(degrees))

    def height(self, x, y):
        return np.asarray(x, dtype=float) * self.gradient


def pose_at(x=0.0, y=0.0, yaw=0.0, ground=0.0):
    """The robot at (x, y) facing yaw, with the sensor right above it."""
    return Pose(x, y, yaw, x, y, ground + SENSOR_HEIGHT)


def detect(people, terrain=None, pose=None, **params):
    detector = Detector(terrain or Flat(), DetectorParams(**params), np.random.default_rng(0))
    return {d.id: d for d in detector.detect(pose or pose_at(), people)}


def person(id, x, y, z=0.0):
    return Person(id, x, y, z)


# Zones


def test_person_ahead_is_detected_where_they_are():
    found = detect([person(1, 10.0, 2.0)])
    assert found[1].zone == FAR
    assert (found[1].x, found[1].y) == pytest.approx((10.0, 2.0))


def test_far_zone_is_120_degrees():
    inside = 10.0 * np.array([math.cos(math.radians(59)), math.sin(math.radians(59))])
    outside = 10.0 * np.array([math.cos(math.radians(61)), math.sin(math.radians(61))])
    found = detect([person(1, *inside), person(2, outside[0], -outside[1])])
    assert set(found) == {1}


def test_far_zone_ends_at_20_m():
    assert set(detect([person(1, 19.9, 0.0), person(2, 20.1, 0.0)])) == {1}


def test_near_zone_sees_all_around_within_3_m():
    people = [person(1, -2.9, 0.0), person(2, 0.0, 2.9), person(3, -3.1, 0.0)]
    found = detect(people)
    assert set(found) == {1, 2}
    assert found[1].zone == found[2].zone == NEAR


def test_position_is_relative_to_the_robot_heading():
    """Facing +y from (5, 5), a person at (5, 15) is 10 m straight ahead."""
    found = detect([person(1, 5.0, 15.0)], pose=pose_at(5.0, 5.0, math.pi / 2))
    assert (found[1].x, found[1].y) == pytest.approx((10.0, 0.0), abs=1e-9)


def test_field_of_view_turns_with_the_robot():
    found = detect([person(1, 0.0, 10.0), person(2, 10.0, 0.0)],
                   pose=pose_at(yaw=math.pi / 2))
    assert set(found) == {1}


# Terrain


def test_high_ridge_hides_a_person_behind_it():
    assert detect([person(1, 10.0, 0.0)], terrain=Ridge(2.0)) == {}


def test_low_ridge_hides_only_the_feet():
    """At 0.6 m the ridge blocks the line to the feet, not to the head."""
    detector = Detector(Ridge(0.6))
    sensor = np.array([0.0, 0.0, SENSOR_HEIGHT])
    assert detector.terrain_blocks(sensor, np.array([10.0, 0.0, 0.2]))
    assert not detector.terrain_blocks(sensor, np.array([10.0, 0.0, 1.6]))
    assert set(detect([person(1, 10.0, 0.0)], terrain=Ridge(0.6))) == {1}


def test_ridge_behind_the_person_hides_nothing():
    assert set(detect([person(1, 4.0, 0.0)], terrain=Ridge(5.0))) == {1}


@pytest.mark.parametrize('degrees', [-20.0, 20.0])
def test_even_slope_hides_nobody(degrees):
    """Up or down a plane, the line stays above the ground."""
    slope = Slope(degrees)
    z = float(slope.height(15.0, 0.0))
    assert set(detect([person(1, 15.0, 0.0, z)], terrain=slope)) == {1}


def test_crest_hides_a_person_beyond_it():
    """Over the top of a hill, the ground in between hides someone below the crest."""

    class Hill:
        def height(self, x, y):
            return 3.0 - np.abs(np.asarray(x, dtype=float) - 6.0) * 0.5

    hill = Hill()
    robot = pose_at(ground=float(hill.height(0.0, 0.0)))
    beyond = person(1, 14.0, 0.0, float(hill.height(14.0, 0.0)))
    assert detect([beyond], terrain=hill, pose=robot) == {}


# People


def test_person_in_front_hides_one_right_behind():
    found = detect([person(1, 5.0, 0.0), person(2, 10.0, 0.0)])
    assert set(found) == {1}


def test_person_one_meter_aside_hides_nobody():
    found = detect([person(1, 5.0, 0.0), person(2, 10.0, 1.0)])
    assert set(found) == {1, 2}


def test_person_behind_the_target_hides_nothing():
    detector = Detector(Flat())
    sensor = np.array([0.0, 0.0, SENSOR_HEIGHT])
    target = np.array([5.0, 0.0, 0.9])
    assert not detector.person_blocks(sensor, target, person(2, 10.0, 0.0))
    assert detector.person_blocks(sensor, np.array([10.0, 0.0, 0.9]), person(1, 5.0, 0.0))


def test_person_standing_lower_hides_only_part():
    """Someone 1 m down a dip covers the feet and waist, not the head."""
    found = detect([person(1, 5.0, 0.0, -1.0), person(2, 10.0, 0.0)])
    assert set(found) == {1, 2}


# Noise


def test_no_noise_by_default():
    for _ in range(3):
        found = detect([person(1, 10.0, 2.0), person(2, 1.0, -1.0)])
        assert (found[1].x, found[1].y) == (10.0, 2.0)
        assert (found[2].x, found[2].y) == (1.0, -1.0)


def test_miss_rate_one_reports_nobody():
    assert detect([person(1, 10.0, 0.0)], miss_rate=1.0) == {}


def test_far_range_error_is_a_fraction_of_the_range():
    detector = Detector(Flat(), DetectorParams(far_range_error=0.1), np.random.default_rng(1))
    ranges = [math.hypot(d.x, d.y) for _ in range(2000)
              for d in detector.detect(pose_at(), [person(1, 15.0, 0.0)])]
    assert np.mean(ranges) == pytest.approx(15.0, abs=0.15)
    assert np.std(ranges) == pytest.approx(1.5, rel=0.1)


def test_near_position_error_is_per_axis():
    detector = Detector(Flat(), DetectorParams(near_position_error=0.05),
                        np.random.default_rng(2))
    xs = [d.x for _ in range(2000) for d in detector.detect(pose_at(), [person(1, 2.0, 0.0)])]
    assert np.std(xs) == pytest.approx(0.05, rel=0.1)


# Parameters


@pytest.mark.parametrize('bad', [
    {'near_range': 0.0}, {'near_range': 25.0}, {'far_fov': 0.0}, {'person_radius': 0.0},
    {'sight_heights': (2.0,)}, {'sight_heights': ()}, {'terrain_step': 0.0},
    {'far_range_error': -0.1}, {'miss_rate': 1.5},
])
def test_invalid_parameters_are_rejected(bad):
    with pytest.raises(ValueError):
        validate(DetectorParams(**bad))


def test_wrap():
    assert wrap(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert wrap(-3 * math.pi / 2) == pytest.approx(math.pi / 2)
