"""Normal travel: the start layout, walking, the team rule and the route's end."""

import numpy as np
import pytest
from conftest import min_distance

from offroad_team.episode import ROBOT_CLEARANCE, make_episode
from offroad_team.team import (
    GAP, LATERAL_DRIFT, LEADER_SPEED, LEADER_SPEED_CHANGE, MEMBER_IDS, MEMBER_MAX_SPEED,
    TEAM_SPAN, State,
)

SEEDS = range(100_000, 100_010)


@pytest.mark.parametrize('scenario', ['S1', 'S6', 'S7'])
@pytest.mark.parametrize('seed', SEEDS)
def test_start_layout(trail, scenario, seed):
    episode = make_episode(trail, scenario, seed)
    team = episode.team
    leader, members = team.leader, team.members
    assert sorted(m.id for m in members) == list(MEMBER_IDS)
    assert leader.s > max(m.s for m in members)
    assert min(m.s for m in members) > 0.0
    for m in members:
        assert GAP[0] <= m.gap <= GAP[1]
    robot = episode.robot_start
    assert 10.0 <= leader.s - robot.s <= 20.0
    assert min(abs(p.s - robot.s) for p in team.people) >= ROBOT_CLEARANCE - 1e-9
    behind = sum(m.s < robot.s for m in members)
    ahead = len(members) - behind
    assert behind >= (2 if scenario == 'S7' else 1)
    if scenario == 'S6':
        assert ahead >= 1
    assert (robot.x, robot.y) == pytest.approx(tuple(trail.point(robot.s)))


def test_same_seed_same_walk(run):
    a, b = run('S4', 100_003), run('S4', 100_003)
    np.testing.assert_array_equal(a.array('s'), b.array('s'))
    np.testing.assert_array_equal(a.array('d'), b.array('d'))
    c = run('S4', 100_004)
    assert not np.array_equal(a.array('s')[-1], c.array('s')[-1])


def test_nobody_moves_in_the_warm_up(trail):
    episode = make_episode(trail, 'S1', 100_000)
    start = [(p.s, p.d) for p in episode.team.people]
    while episode.team.moving_time < 0.0:
        episode.step(None)
    assert [(p.s, p.d) for p in episode.team.people] == start
    assert all(p.state == State.STOPPED for p in episode.team.people)


@pytest.mark.parametrize('seed', SEEDS)
def test_normal_travel(run, seed):
    r = run('S1', seed)
    v, d, s = r.array('v'), r.array('d'), r.array('s')
    base = r.episode.team.leader_speed
    assert LEADER_SPEED[0] <= base <= LEADER_SPEED[1]
    walking = r.array('state')[:, 0] == State.WALKING
    # Once up to speed, the leader stays within the speed's range of change.
    steady = walking & (r.array('time') > 10.0)
    assert np.all(v[steady, 0] <= base * (1 + LEADER_SPEED_CHANGE) + 1e-9)
    assert np.all(v[steady, 0] >= base * (1 - LEADER_SPEED_CHANGE) - 1e-9)
    assert np.all(v[:, 1:] <= MEMBER_MAX_SPEED + 1e-9)
    assert np.all(v >= -1e-9), 'nobody walks back in normal travel'
    assert np.abs(d).max() <= LATERAL_DRIFT + 1e-9
    assert min_distance(r) > 2.5
    # Members settle at their own gap behind the person ahead.
    late = r.array('time') > 60.0
    order = np.argsort(-s[late], axis=1)
    for row, idx in zip(s[late], order):
        for ahead, behind in zip(idx[:-1], idx[1:]):
            gap = r.episode.team.people[behind].gap
            assert row[ahead] - row[behind] == pytest.approx(gap, abs=1.0)


def test_leader_stops_at_the_route_end(run):
    # The fastest leader among these seeds reaches the end before 240 s.
    finished = [run('S1', seed) for seed in SEEDS]
    reached = [r for r in finished if r.array('s')[-1, 0] >= r.episode.team.route_end - 1e-6]
    assert reached, 'no leader reached the end'
    for r in reached:
        assert r.array('state')[-1, 0] == State.STOPPED
        assert r.array('v')[-1, 0] == pytest.approx(0.0, abs=0.06)


@pytest.mark.parametrize('seed', SEEDS)
def test_team_rule(run, seed):
    """S5 rests the last member long enough that the leader waits; the span stays <= 30 m."""
    r = run('S5', seed)
    s = r.array('s')
    span = s[:, 0] - s[:, 1:].min(axis=1)
    assert span.max() <= TEAM_SPAN
    assert np.any(r.array('state')[:, 0] == State.WAITING)
