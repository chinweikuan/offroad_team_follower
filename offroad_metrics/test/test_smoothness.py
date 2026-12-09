"""Smoothness metrics on small hand-made episodes."""

import math

import numpy as np
import pytest

from offroad_metrics.episode import Episode
from offroad_metrics.smoothness import jerk, rms_jerk, smoothness_metrics, steering_reversals

DT = 0.1


def episode(speed=None, turn=None, time=None):
    n = len(speed if speed is not None else turn)
    time = np.arange(n) * DT if time is None else np.asarray(time, dtype=float)
    return Episode(time=time, robot_s=np.zeros(n),
                   robot_speed=np.zeros(n) if speed is None else np.asarray(speed, float),
                   people_s=np.zeros((n, 1)), people_state=np.ones((n, 1), dtype=np.uint8),
                   leader=0, robot_turn=np.zeros(n) if turn is None else np.asarray(turn, float))


def test_constant_acceleration_has_no_jerk():
    t = np.arange(50) * DT
    assert rms_jerk(episode(speed=0.5 * t)) == pytest.approx(0.0, abs=1e-9)


def test_jerk_of_a_cubic_speed_profile():
    # v = t^3 / 6: jerk = t; RMS over the rows, away from the ends.
    t = np.arange(100) * DT
    j = jerk(episode(speed=t ** 3 / 6.0))
    assert j[5:-5] == pytest.approx(t[5:-5], abs=0.02)


def test_jerk_is_not_taken_across_a_gap_between_rows():
    # A step in speed hidden in a 3 s gap: each side is smooth on its own.
    time = np.r_[np.arange(20) * DT, 5.0 + np.arange(20) * DT]
    speed = np.r_[np.zeros(20), np.full(20, 1.0)]
    assert rms_jerk(episode(speed=speed, time=time)) == pytest.approx(0.0, abs=1e-9)


def test_reversals_count_side_changes_beyond_the_threshold():
    turn = [0.0, 0.2, 0.05, -0.05, -0.2, 0.0, 0.3, 0.3, -0.15]
    assert steering_reversals(episode(turn=turn)) == 3


def test_noise_around_zero_is_not_a_reversal():
    rng = np.random.default_rng(0)
    assert steering_reversals(episode(turn=rng.normal(0.0, 0.03, 600))) == 0


def test_reversals_per_minute():
    turn = np.tile(np.r_[np.full(10, 0.5), np.full(10, -0.5)], 30)  # 60 s, 59 reversals
    m = smoothness_metrics(episode(turn=turn))
    assert m['steering_reversals'] == 59
    assert m['reversals_per_min'] == pytest.approx(59.0, rel=0.01)
    assert not math.isnan(m['rms_jerk'])
