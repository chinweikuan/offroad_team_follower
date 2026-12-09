"""Terrain metrics on small hand-made episodes."""

import math

import numpy as np
import pytest
from offroad_team.team import State

from offroad_metrics.episode import Episode
from offroad_metrics.terrain import stuck, stuck_events, terrain_metrics, tipped

DT = 0.1


def episode(robot_x, leader_s, leader_state=State.WALKING, tilt_deg=0.0):
    robot_x = np.asarray(robot_x, dtype=float)
    n = len(robot_x)
    return Episode(
        time=np.arange(n) * DT, robot_s=robot_x, robot_speed=np.zeros(n),
        people_s=np.broadcast_to(np.asarray(leader_s, dtype=float), (n,))[:, None].copy(),
        people_state=np.broadcast_to(np.asarray(leader_state, dtype=np.uint8), (n,))[:, None].copy(),
        leader=0, robot_pose=np.column_stack([robot_x, np.zeros(n), np.zeros(n)]),
        people_xy=np.zeros((n, 1, 2)), filter_cause=np.zeros(n, dtype=np.uint8),
        tilt=np.radians(np.broadcast_to(np.asarray(tilt_deg, dtype=float), (n,))))


def test_tipping_over_is_a_tilt_over_60_degrees():
    assert not tipped(episode(np.zeros(10), 15.0, tilt_deg=59.0))
    assert tipped(episode(np.zeros(10), 15.0, tilt_deg=np.r_[np.zeros(9), 61.0]))
    assert terrain_metrics(episode(np.zeros(10), 15.0, tilt_deg=30.0))['max_tilt_deg'] == 30.0


def test_standing_while_the_leader_walks_away_is_stuck_after_10_s():
    ep = episode(np.zeros(200), 25.0)  # 25 m behind a walking leader, not moving
    rows = stuck(ep)
    assert not rows[:100].any() and rows[100:].all()
    assert stuck_events(ep, rows) == [pytest.approx(10.0)]
    assert terrain_metrics(ep)['stuck_s'] == pytest.approx(10.0, abs=0.15)


def test_not_stuck_when_close_to_the_leader_or_the_leader_does_not_walk():
    assert not stuck(episode(np.zeros(200), 15.0)).any()
    assert not stuck(episode(np.zeros(200), 25.0, State.STOPPED)).any()
    assert not stuck(episode(np.zeros(200), 25.0, State.BACKTRACKING)).any()


def test_creeping_is_not_stuck_and_the_situation_must_last():
    # Creeping 0.15 m in 10 s: moving.
    assert not stuck(episode(np.arange(200) * 0.0015, 25.0)).any()
    # The leader stops for a moment after 6 s: the 10 s start again.
    state = np.full(200, State.WALKING)
    state[60] = State.STOPPED
    rows = stuck(episode(np.zeros(200), 25.0, state))
    assert not rows[:161].any() and rows[161:].all()


def test_moving_off_and_getting_stuck_again_counts_twice():
    robot = np.r_[np.zeros(150), np.linspace(0.0, 2.0, 20), np.full(150, 2.0)]
    ep = episode(robot, 30.0)
    assert len(stuck_events(ep)) == 2
    assert not math.isnan(terrain_metrics(ep)['max_tilt_deg'])
