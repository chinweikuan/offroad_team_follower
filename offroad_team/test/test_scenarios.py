"""Scenario events: each happens as designed, or is reported as not triggered."""

import numpy as np
import pytest
from conftest import min_distance

from offroad_team import scenarios
from offroad_team.scenarios import (
    AHEAD_REST, BACKTRACK_DISTANCE, LAST_REST, STOP_DURATION, WINDOW_CLOSE, WINDOW_OPEN,
    Status,
)
from offroad_team.team import State

SEEDS = range(100_000, 100_010)


def event_rows(r):
    """The row the event started from: the state the scenario saw when it started it."""
    start = r.episode.scenario.start_time
    k = int(np.searchsorted(r.array('time'), start - 1e-6))
    return k


def test_seed_split():
    assert scenarios.split_of(0) == 'train'
    assert scenarios.split_of(9_999) == 'train'
    assert scenarios.split_of(100_000) == 'test'
    for seed in (10_000, 99_999, -1):
        with pytest.raises(ValueError):
            scenarios.split_of(seed)
    scenarios.check('S1', 5)
    scenarios.check('S7', 100_000)
    for name in scenarios.TEST_ONLY:
        with pytest.raises(ValueError):
            scenarios.check(name, 5)
    with pytest.raises(ValueError):
        scenarios.check('S9', 100_000)


@pytest.mark.parametrize('name', ['S1', 'S8'])
def test_no_event(run, name):
    r = run(name, 100_000, duration=130.0)
    assert set(r.status) == {Status.NONE}


@pytest.mark.parametrize('seed', SEEDS)
def test_s2_leader_stops(run, seed):
    r = run('S2', seed)
    sc = r.episode.scenario
    assert sc.status == Status.DONE and sc.person_ids == [0]
    assert WINDOW_OPEN[0] <= sc.start_time <= WINDOW_OPEN[1] + 0.1
    assert STOP_DURATION[0] <= sc.duration <= STOP_DURATION[1]
    t, state = r.array('time'), r.array('state')[:, 0]
    during = (t >= sc.start_time + 0.1) & (t < sc.start_time + sc.duration)
    assert np.all(state[during] == State.STOPPED)
    # Stopped within 2 s of braking, and walking again afterwards.
    braked = during & (t > sc.start_time + 2.0)
    assert np.all(r.array('v')[braked, 0] == pytest.approx(0.0, abs=1e-9))
    assert np.any(state[t > sc.start_time + sc.duration + 1.0] == State.WALKING)


@pytest.mark.parametrize('seed', SEEDS)
def test_s3_leader_backtracks_and_passes_beside(run, seed):
    r = run('S3', seed)
    sc = r.episode.scenario
    assert sc.status == Status.DONE
    assert BACKTRACK_DISTANCE[0] <= sc.distance <= BACKTRACK_DISTANCE[1]
    s0 = r.array('s')[:, 0]
    k = event_rows(r)
    # The leader brakes from walking forward, then walks back to the turning point.
    turn = r.episode.scenario._backtrack_to
    assert s0[k] - turn == pytest.approx(sc.distance, abs=1e-6)
    assert s0[k:].min() == pytest.approx(turn, abs=0.1)
    assert np.any(r.array('state')[:, 0] == State.BACKTRACKING)
    assert min_distance(r) > 0.85  # passing people on the side, not through them


@pytest.mark.parametrize('seed', SEEDS)
def test_s4_member_behind_overtakes_the_robot(run, seed):
    r = run('S4', seed)
    sc = r.episode.scenario
    assert sc.status == Status.DONE and len(sc.person_ids) == 1
    i = r.index(sc.person_ids[0])
    k = event_rows(r)
    s, robot = r.array('s')[:, i], r.array('robot_s')
    assert s[k] < robot[k], 'picked from behind the robot'
    overtaking = r.array('state')[:, i] == State.OVERTAKING
    first = k + int(np.argmax(overtaking[k:]))
    end = first + int(np.argmin(overtaking[first:]))  # the first row after the overtake
    assert overtaking[first] and end > first
    assert s[end] > robot[end], 'ahead of the robot when the overtake ends'
    side = sc.sides[0]
    assert np.max(side * r.array('d')[overtaking, i]) >= 0.95  # on the drawn side
    assert min_distance(r) > 0.85


@pytest.mark.parametrize('seed', SEEDS)
def test_s5_last_member_rests(run, seed):
    r = run('S5', seed)
    sc = r.episode.scenario
    assert sc.status == Status.DONE
    assert LAST_REST[0] <= sc.duration <= LAST_REST[1]
    i = r.index(sc.person_ids[0])
    k = event_rows(r)
    s = r.array('s')
    assert s[k, i] == s[k, 1:].min(), 'the last member'
    assert np.any(r.array('state')[:, i] == State.RESTING)


@pytest.mark.parametrize('seed', SEEDS)
def test_s6_member_ahead_of_the_robot_rests(run, seed):
    r = run('S6', seed)
    sc = r.episode.scenario
    assert sc.status == Status.DONE
    assert AHEAD_REST[0] <= sc.duration <= AHEAD_REST[1]
    i = r.index(sc.person_ids[0])
    k = event_rows(r)
    s, robot = r.array('s'), r.array('robot_s')
    members_ahead = [s[k, j] for j in range(1, 4) if s[k, j] > robot[k]]
    assert s[k, i] == min(members_ahead), 'the nearest member ahead of the robot'
    resting = r.array('state')[:, i] == State.RESTING
    braked = resting & (r.array('time') > sc.start_time + 2.0)
    assert np.ptp(s[braked, i]) < 1e-6, 'stays put once it has stopped'
    assert min_distance(r) > 0.85  # others pass on the side


@pytest.mark.parametrize('seed', SEEDS)
def test_s7_two_overtake_at_once(run, seed):
    r = run('S7', seed)
    sc = r.episode.scenario
    assert sc.status == Status.DONE and len(sc.person_ids) == 2
    k = event_rows(r)
    state, t = r.array('state'), r.array('time')
    starts = []
    for pid in sc.person_ids:
        i = r.index(pid)
        assert r.array('s')[k, i] < r.array('robot_s')[k], 'picked from behind the robot'
        starts.append(t[np.argmax(state[:, i] == State.OVERTAKING)])
    assert abs(starts[1] - starts[0]) <= 3.0 + 0.2
    assert min_distance(r) > 0.85


def test_not_triggered_without_anyone_behind_the_robot(run):
    # The robot waits at the trail's start, behind everyone: no member can overtake it.
    r = run('S4', 100_000, robot=0.0, duration=WINDOW_CLOSE + 1.0)
    assert r.status[-1] == Status.NOT_TRIGGERED
    assert np.all(r.array('state') != State.OVERTAKING)


def test_member_events_wait_for_the_robot(run):
    r = run('S6', 100_000, robot=None, duration=WINDOW_CLOSE + 1.0)
    assert r.status[-1] == Status.NOT_TRIGGERED
    # Events of the leader need no robot.
    r = run('S2', 100_000, robot=None, duration=WINDOW_CLOSE + 1.0)
    assert r.episode.scenario.status in (Status.ACTIVE, Status.DONE)
