"""People step around the robot (ADR 0012, implementation note of 2026-12-07)."""

import numpy as np
import pytest
from conftest import person_caused_gaps, robot_gaps

from offroad_team.episode import make_episode
from offroad_team.team import (DT, LATERAL_DRIFT, ROBOT_CONTACT, ROBOT_KEEP, ROBOT_PASS_OFFSET,
                               ROBOT_PATIENCE, ROBOT_SLOWER, Robot)

SEEDS = range(100_000, 100_010)
SCENARIOS = ['S1', 'S2', 'S3', 'S4', 'S5', 'S6', 'S7']
# Passing at ROBOT_PASS_OFFSET between centers leaves 1.1 - 0.26 - 0.25 m beside the
# robot; the robot keeps 0.5 m (requirements, 5.2).
CLEARANCE = 0.5  # m, body to body
# A member does not slow down for the robot: when the robot keeps its place just ahead
# of them and brakes, at the route's end, they come closer (0.24 m in 30 seeds).
NO_CONTACT = 0.2  # m


@pytest.mark.parametrize('scenario', SCENARIOS)
@pytest.mark.parametrize('seed', SEEDS)
def test_nobody_walks_through_a_robot_standing_on_the_trail(trail, run, scenario, seed):
    """The robot stands where it starts, as with the method none: everyone behind it
    walks around it."""
    start = make_episode(trail, scenario, seed).robot_start.s
    r = run(scenario, seed, robot=start)
    gaps = robot_gaps(r)
    assert gaps.min() > CLEARANCE
    # Someone did pass it: a member was behind and the leader walks away.
    passed = (r.array('s')[-1] > start).sum() - (r.array('s')[0] > start).sum()
    assert passed >= 1


@pytest.mark.parametrize('scenario', SCENARIOS)
@pytest.mark.parametrize('seed', SEEDS)
def test_nobody_walks_into_a_robot_keeping_its_place(run, scenario, seed):
    """The stand-in keeps its distance behind the leader and drives into people who
    stop (S3, S6) or end an overtake in front of it (S4, S7); the people themselves never
    walk into it."""
    assert np.nanmin(person_caused_gaps(run(scenario, seed)), initial=np.inf) > NO_CONTACT


@pytest.mark.parametrize('seed', SEEDS)
def test_a_robot_keeping_its_place_does_not_make_anyone_step_aside(run, seed):
    """Members a little faster than the robot for a moment would reach it only after
    many seconds: they keep walking as without a robot."""
    assert np.abs(run('S1', seed).array('d')).max() <= LATERAL_DRIFT + 1e-9


def test_a_robot_off_the_trail_is_not_in_the_way(trail, run):
    start = make_episode(trail, 'S1', 100_000).robot_start.s
    r = run('S1', 100_000, robot=(start, 3.0))
    assert np.abs(r.array('d')).max() <= LATERAL_DRIFT + 1e-9


def test_nobody_steps_sideways_into_the_robot_alongside(trail):
    """A member walking beside the robot, drawn back toward the trail's center, stays
    out of it."""
    episode = make_episode(trail, 'S1', 100_000)
    team = episode.team
    while team.moving_time < 20.0:
        team.step()
    member = team.members[0]
    member.d, member.lateral_target = -ROBOT_PASS_OFFSET + 0.05, 0.0
    robot_s = member.s
    for _ in range(30):
        robot_s += member.v * DT
        team.step(robot=Robot(robot_s, 0.0, member.v))
        assert member.d <= -ROBOT_PASS_OFFSET + 0.05 + 1e-9


def _walk_behind(trail, robot_slower, start_body_gap=0.8, seconds=60.0, slow_for=None):
    """A member right behind a robot driving robot_slower m/s slower than they walk, for
    slow_for s (all the time if None), then at their pace: the member's last place
    behind it (m, body to body, negative once past) and the smallest gap."""
    episode = make_episode(trail, 'S1', 100_000)
    team = episode.team
    while team.moving_time < 20.0:
        team.step()
    member = team.members[0]
    member.d = 0.0
    robot_s = member.s + ROBOT_CONTACT + start_body_gap
    walk = member.v
    gaps = []
    for k in range(int(seconds / DT)):
        slow = slow_for is None or k * DT < slow_for
        v = max(walk - (robot_slower if slow else 0.0), 0.0)
        robot_s += v * DT
        team.step(robot=Robot(robot_s, 0.0, v))
        along = abs(robot_s - member.s) - 0.35
        across = abs(member.d) - 0.26
        gaps.append(np.hypot(max(along, 0.0), max(across, 0.0))
                    + min(max(along, across), 0.0) - 0.25)
    return robot_s - member.s - ROBOT_CONTACT, min(gaps)


def test_members_keep_their_distance_behind_a_robot_at_their_pace(trail):
    """A member 0.8 m behind a robot a little slower than they walk falls back to 1.5 m,
    body to body, and stays behind it, instead of tailgating it (ADR 0012, note of
    2026-12-12)."""
    behind, smallest = _walk_behind(trail, robot_slower=0.04)
    assert behind == pytest.approx(ROBOT_KEEP - ROBOT_CONTACT, abs=0.2)
    assert smallest > 0.5


def test_a_robot_slow_for_a_moment_is_not_passed(trail):
    """A robot starting off, or slowing for the safety distance, is waited for."""
    behind, smallest = _walk_behind(trail, robot_slower=ROBOT_SLOWER + 0.1,
                                    start_body_gap=1.5, slow_for=ROBOT_PATIENCE - 2.0)
    assert behind > 0.0 and smallest > 0.5


def test_a_robot_much_slower_is_passed(trail):
    """A robot slower than they walk by more than ROBOT_SLOWER for ROBOT_PATIENCE is
    passed, as before (seed 100017 of the trail method came within 0.02 m when it was
    not)."""
    behind, smallest = _walk_behind(trail, robot_slower=ROBOT_SLOWER + 0.1)
    assert behind < 0.0  # they did pass it
    assert smallest > CLEARANCE - 0.15


def test_the_robot_speed_is_averaged_over_repeated_positions(trail):
    """The team node may take several steps with the same robot position; the speed the
    people see is still the robot's."""
    episode = make_episode(trail, 'S1', 100_000)
    s = episode.robot_start.s
    seen = []
    for k in range(100):
        if k % 3 == 0:  # a new position every third step, 0.5 m/s on average
            s += 0.5 * 3 * DT
        robot = episode._robot(*trail.point(s))
        seen.append(robot.v)
        episode.team.step(robot=robot)
    assert np.asarray(seen[20:]) == pytest.approx(0.5, abs=0.15)
