"""When an episode ends (ADR 0013)."""

import math

import pytest

from offroad_episode.ending import (
    EDGE_MARGIN, LENGTH, STUCK_LEADER_DISTANCE, STUCK_MOVE, STUCK_TIME, TIP_ANGLE, End,
    Ending, Sample,
)
from offroad_episode.run_episodes import parse_seeds
from offroad_team.team import WARMUP

DT = 0.1


def sample(time, robot=(0.0, 0.0), leader=15.0, tilt=0.0, walking=True, at_end=False):
    """leader: m along the trail from the robot to the leader."""
    return Sample(time, robot[0], robot[1], tilt, leader, walking, at_end)


def run(ending, samples):
    """The first end and its time."""
    for s in samples:
        end, _ = ending.update(s)
        if end != End.NONE:
            return end, s.time
    return End.NONE, None


def steps(start, stop):
    n = round((stop - start) / DT)
    return [start + k * DT for k in range(n + 1)]


def test_time_is_up():
    end, at = run(Ending(100, 20), [sample(t) for t in steps(0, WARMUP + LENGTH + 1)])
    assert end == End.TIME and at == pytest.approx(WARMUP + LENGTH)


def test_route_end():
    assert Ending(100, 20).update(sample(50.0, at_end=True))[0] == End.ROUTE


def test_tipped():
    e = Ending(100, 20)
    assert e.update(sample(10.0, tilt=TIP_ANGLE - 0.01))[0] == End.NONE
    assert e.update(sample(10.1, tilt=TIP_ANGLE + 0.01))[0] == End.TIPPED


@pytest.mark.parametrize('robot', [(99.5, 0.0), (-99.5, 0.0), (0.0, 19.5), (0.0, -19.5)])
def test_left_the_map_within_the_margin_of_its_edge(robot):
    """A robot driving straight left the 40 m wide strip at y = -19.7 m with its
    wheels off the ground and tipped over first (ADR 0017)."""
    assert Ending(100, 20).update(sample(10.0, robot=robot))[0] == End.LEFT_MAP


def test_inside_the_margin_is_on_the_map():
    inside = 20.0 - EDGE_MARGIN - 0.01
    assert Ending(100, 20).update(sample(10.0, robot=(0.0, inside)))[0] == End.NONE


def far_leader():
    return STUCK_LEADER_DISTANCE + 1.0


def test_stuck_after_the_time_with_the_leader_far_and_walking():
    times = steps(WARMUP, WARMUP + STUCK_TIME + 1.0)
    end, at = run(Ending(100, 20), [sample(t, leader=far_leader()) for t in times])
    assert end == End.STUCK and at == pytest.approx(WARMUP + STUCK_TIME)


def test_not_stuck_when_the_robot_moves():
    # 0.6 m over 30 s: slow, but more than STUCK_MOVE.
    speed = (STUCK_MOVE + 0.1) / STUCK_TIME
    times = steps(WARMUP, WARMUP + 2 * STUCK_TIME)
    samples = [sample(t, robot=(speed * (t - WARMUP), 0.0),
                      leader=STUCK_LEADER_DISTANCE + 2.0)
               for t in times]
    assert run(Ending(100, 20), samples)[0] == End.NONE


@pytest.mark.parametrize('case', ['leader stopped', 'leader close', 'warm-up'])
def test_standing_still_is_fine_when_the_rules_say_so(case):
    """Not stuck: the leader stopped or walking back, within 20 m, or the warm-up."""
    if case == 'warm-up':
        times = steps(0.0, WARMUP - DT)
    else:
        times = steps(WARMUP, WARMUP + 2 * STUCK_TIME)
    samples = [sample(t, leader=10.0 if case == 'leader close' else far_leader(),
                      walking=case != 'leader stopped') for t in times]
    assert run(Ending(100, 20), samples)[0] == End.NONE


def test_the_stuck_clock_restarts_when_the_situation_breaks():
    """The leader stops for a moment 20 s in: 30 s more are needed from then."""
    times = steps(WARMUP, WARMUP + 60.0)
    samples = [sample(t, leader=far_leader(),
                      walking=not (WARMUP + 20.0 <= t < WARMUP + 21.0)) for t in times]
    end, at = run(Ending(100, 20), samples)
    assert end == End.STUCK and at == pytest.approx(WARMUP + 21.0 + STUCK_TIME)


def test_tilt_wins_over_time():
    e = Ending(100, 20)
    end, detail = e.update(sample(WARMUP + LENGTH + 1, tilt=math.radians(80)))
    assert end == End.TIPPED and '80' in detail


def test_parse_seeds():
    assert parse_seeds('100000-100002,100010') == [100000, 100001, 100002, 100010]
    assert parse_seeds('5') == [5]
