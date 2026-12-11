"""Task metrics on small hand-made episodes (ADR 0013: each metric gets unit tests)."""

import csv
import io
import json
import math

import numpy as np
import pytest
from offroad_team.team import WARMUP, State
from offroad_team.trail import Trail

from offroad_metrics.compute import episode_row, write_csv
from offroad_metrics.episode import GAP_LIMIT, Episode
from offroad_metrics.task import (
    in_range_fraction, leader_stops, someone_behind_any, someone_behind_fraction,
    task_metrics)

DT = 0.1
W, S, B, WT, R, OT = (State.WALKING, State.STOPPED, State.BACKTRACKING, State.WAITING,
                      State.RESTING, State.OVERTAKING)


def episode(robot_s, leader_s, leader_state, others=(), speed=None, time=None):
    """Rows every DT s; others: (s, state) arrays of members."""
    robot_s = np.asarray(robot_s, dtype=float)
    n = len(robot_s)
    time = np.arange(n) * DT if time is None else np.asarray(time, dtype=float)
    columns = [(np.broadcast_to(leader_s, n), np.broadcast_to(leader_state, n))]
    columns += [(np.broadcast_to(s, n), np.broadcast_to(st, n)) for s, st in others]
    if speed is None:
        speed = np.append(np.diff(robot_s) / np.diff(time), 0.0)
    return Episode(time=time, robot_s=robot_s, robot_speed=np.asarray(speed, dtype=float),
                   people_s=np.stack([c[0] for c in columns], axis=1).astype(float),
                   people_state=np.stack([c[1] for c in columns], axis=1).astype(np.uint8),
                   leader=0)


# Same-direction travel 10 to 20 m from the leader.

def test_in_range_counts_only_same_direction_travel():
    # 50 rows walking: 25 at 15 m, 25 at 25 m; then 50 rows stopped at 30 m.
    robot = np.zeros(100)
    leader = np.r_[np.full(25, 15.0), np.full(25, 25.0), np.full(50, 30.0)]
    state = np.r_[np.full(50, W), np.full(50, S)]
    assert in_range_fraction(episode(robot, leader, state)) == pytest.approx(0.5, abs=0.02)


@pytest.mark.parametrize('state', [S, WT, B])
def test_no_same_direction_travel_without_walking(state):
    assert math.isnan(in_range_fraction(episode(np.zeros(20), 15.0, state)))


def test_range_edges_are_in_and_the_robot_ahead_is_out():
    ep = episode(np.zeros(4), np.array([10.0, 20.0, 20.1, -5.0]), W)
    assert in_range_fraction(ep) == pytest.approx(0.5)


def test_a_gap_between_rows_counts_only_up_to_the_limit():
    # In range for 10 rows, then a 5 s gap, then out of range for 10 rows.
    time = np.r_[np.arange(10) * DT, 5.9 + np.arange(10) * DT]
    leader = np.r_[np.full(10, 15.0), np.full(10, 30.0)]
    ep = episode(np.zeros(20), leader, W, time=time, speed=np.zeros(20))
    assert ep.gaps == 1
    # 9 rows of 0.1 s and one standing for the gap, capped at GAP_LIMIT, against 1.0 s.
    expected = (0.9 + GAP_LIMIT) / (0.9 + GAP_LIMIT + 1.0)
    assert in_range_fraction(ep) == pytest.approx(expected)


# Someone behind the robot.

def test_someone_behind_counts_resting_members_and_the_leader():
    robot = np.full(40, 10.0)
    member = np.r_[np.full(10, 5.0), np.full(10, 15.0), np.full(20, 15.0)]
    member_state = np.r_[np.full(10, R), np.full(30, W)]
    leader = np.r_[np.full(30, 20.0), np.full(10, 8.0)]  # the robot passes the leader
    ep = episode(robot, leader, W, others=[(member, member_state)])
    # Behind: the resting member for 10 rows, nobody for 20, the leader for 10.
    assert someone_behind_fraction(ep) == pytest.approx(0.5, abs=0.03)


def passing(state, at=10, rows=20):
    """A member 2 m behind the robot (at s 10) who passes it at row `at`, 2 m ahead
    after; their state."""
    return np.r_[np.full(at, 8.0), np.full(rows - at, 12.0)], np.full(rows, state)


def test_a_scripted_overtake_that_leaves_nobody_behind_is_excused():
    ep = episode(np.full(20, 10.0), 30.0, W, others=[passing(OT)])
    assert someone_behind_fraction(ep) == pytest.approx(1.0)
    assert someone_behind_any(ep) == pytest.approx(0.5, abs=0.03)
    assert task_metrics(ep)['someone_behind_excused_s'] == pytest.approx(1.0, abs=0.1)


def test_being_passed_by_someone_walking_still_counts():
    ep = episode(np.full(20, 10.0), 30.0, W, others=[passing(W)])
    assert someone_behind_fraction(ep) == pytest.approx(0.5, abs=0.03)
    # Nor backing past someone: the robot's own move.
    robot = np.r_[np.full(10, 10.0), np.full(10, 7.0)]
    ep = episode(robot, 30.0, W, others=[(np.full(20, 8.0), np.full(20, W))])
    assert someone_behind_fraction(ep) == pytest.approx(0.5, abs=0.03)


def test_only_when_nobody_is_left_behind_and_until_someone_is_again():
    # Two overtake in turn; only after the second is nobody behind.
    first, second = passing(OT, at=5), passing(OT, at=10)
    ep = episode(np.full(20, 10.0), 30.0, W, others=[first, second])
    assert someone_behind_fraction(ep) == pytest.approx(1.0)
    # Then the robot passes someone resting, who is behind it again; then loses them by
    # driving back past them (counted).
    robot = np.r_[np.full(10, 10.0), np.full(5, 14.0), np.full(5, 12.0)]
    resting = (np.full(20, 13.0), np.full(20, R))
    overtaker = (np.r_[np.full(10, 8.0), np.full(10, 20.0)], np.full(20, OT))
    ep = episode(robot, 30.0, W, others=[overtaker, resting])
    # Behind: the overtaker for 10 rows, the resting member for 5, nobody for 5 (counted).
    assert someone_behind_fraction(ep) == pytest.approx(0.75, abs=0.03)


# Correct stops.

def stop_episode(robot_s, stop_at=20, stop_rows=150, rows=250, leader_at=15.0):
    """The leader walks, stops from row stop_at for stop_rows rows, then walks on."""
    state = np.full(rows, W)
    state[stop_at:stop_at + stop_rows] = S
    return episode(robot_s, leader_at, state)


def test_a_robot_that_stops_within_20_m_stops_correctly():
    robot = np.r_[np.linspace(0.0, 1.0, 30), np.full(220, 1.0)]  # stops at row 30
    stops = leader_stops(stop_episode(robot))
    assert len(stops) == 1 and stops[0].evaluated and stops[0].correct


def test_a_robot_still_driving_at_the_deadline_does_not():
    robot = np.r_[np.linspace(0.0, 3.0, 100), np.full(150, 3.0)]  # stops after 8 s
    assert not leader_stops(stop_episode(robot))[0].correct


def test_a_robot_that_stops_beyond_20_m_does_not():
    # Leader at 30 m; the robot stops at once, 30 m away (deadline 5 + 10 s).
    stops = leader_stops(stop_episode(np.zeros(250), leader_at=30.0, stop_rows=200))
    assert stops[0].evaluated and not stops[0].correct
    assert stops[0].deadline == pytest.approx(2.0 + 15.0)


def test_a_far_robot_gets_time_to_close_in():
    # 25 m away when the leader stops: 5 m to close at up to 1 m/s, deadline 5 + 5 s.
    robot = np.r_[np.zeros(20), np.linspace(0.0, 6.0, 80), np.full(150, 6.0)]
    stops = leader_stops(stop_episode(robot, leader_at=25.0))
    assert stops[0].deadline == pytest.approx(2.0 + 10.0)
    assert stops[0].correct  # stopped 19 m away after 8 s; only 5 s would have failed


def test_short_stops_and_stops_at_the_start_or_end_are_not_evaluated():
    robot = np.zeros(250)
    assert not leader_stops(stop_episode(robot, stop_rows=40))[0].evaluated   # 4 s
    assert leader_stops(stop_episode(robot, stop_at=0)) == []                 # warm-up
    assert not leader_stops(stop_episode(robot, stop_at=230))[0].evaluated    # episode ends


def test_stopped_then_waiting_is_one_stop():
    state = np.full(250, W)
    state[20:80], state[80:200] = S, WT
    stops = leader_stops(episode(np.zeros(250), 15.0, state))
    assert len(stops) == 1 and stops[0].correct


def test_task_metrics_summarise_the_stops():
    m = task_metrics(stop_episode(np.zeros(250)))
    assert (m['stops_total'], m['stops_evaluated'], m['stops_correct'],
            m['correct_stop_rate']) == (1, 1, 1, 1.0)
    assert math.isnan(task_metrics(episode(np.zeros(20), 15.0, W))['correct_stop_rate'])


# Reading recorded episodes.

def write_recording(tmp_path, name, saved=True, start=10.0, rows=200):
    meta = {'scenario': 'S1', 'seed': 1, 'method': 'test', 'commit': 'abc', 'end': 'time',
            'failure': False, 'saved': saved}
    (tmp_path / f'{name}.json').write_text(json.dumps(meta))
    if not saved:
        return
    time = start - 1.0 + np.arange(rows) * DT
    n = len(time)
    pose = np.zeros((n, 6))
    people = np.zeros((n, 2, 3))
    people[:, 0, 0] = 15.0   # the leader, 15 m along a straight trail
    people[:, 1, 0] = -3.0   # a member behind
    np.savez(tmp_path / f'{name}.npz', time=time, episode_start=start, robot_pose=pose,
             robot_twist=np.zeros((n, 2)), people_xyz=people, people_ids=np.array([0, 1]),
             people_state=np.full((n, 2), int(W), dtype=np.uint8),
             filter_cause=np.zeros(n, dtype=np.uint8), roll=np.zeros(n), pitch=np.zeros(n))


def test_episode_rows_from_recordings(tmp_path):
    trail = Trail(np.array([[x, 0.0] for x in np.linspace(-10.0, 50.0, 61)]))
    write_recording(tmp_path, 'S1_1')
    write_recording(tmp_path, 'S1_2', saved=False)
    ok, missing = (episode_row(tmp_path / f'S1_{k}.json', trail) for k in (1, 2))
    assert ok['status'] == 'ok' and missing['status'] == 'not_saved'
    # 20 s of rows from 1 s before the start: the warm-up's 5 s are left out.
    assert ok['duration_s'] == pytest.approx(20.0 - 1.0 - WARMUP, abs=0.15)
    assert ok['in_range_fraction'] == pytest.approx(1.0)
    assert ok['someone_behind_fraction'] == pytest.approx(1.0)

    out = io.StringIO()
    write_csv([ok, missing], out)
    table = list(csv.DictReader(io.StringIO(out.getvalue())))
    assert table[1]['status'] == 'not_saved' and table[1]['in_range_fraction'] == ''
