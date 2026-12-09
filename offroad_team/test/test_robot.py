"""People step around the robot (ADR 0012, implementation note of 2026-12-07)."""

import numpy as np
import pytest
from conftest import person_caused_gaps, robot_gaps

from offroad_team.episode import make_episode
from offroad_team.team import DT, LATERAL_DRIFT, ROBOT_CONTACT, ROBOT_PASS_OFFSET, Robot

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


def test_someone_a_little_faster_does_not_tailgate_the_robot(trail):
    """A member 0.04 m/s faster than the robot ahead would reach it only within
    ROBOT_PASS_TIME once almost touching; they pass it from ROBOT_PASS_GAP instead
    (seed 100017 of the trail method came within 0.02 m)."""
    episode = make_episode(trail, 'S1', 100_000)
    team = episode.team
    while team.moving_time < 20.0:
        team.step()
    member = team.members[0]
    member.d = 0.0
    robot_s = member.s + ROBOT_CONTACT + 0.8  # 0.8 m behind it, body to body
    gaps = []
    for _ in range(int(60.0 / DT)):
        v = max(member.v - 0.04, 0.0)
        robot_s += v * DT
        team.step(robot=Robot(robot_s, 0.0, v))
        along = abs(robot_s - member.s) - 0.35
        across = abs(member.d) - 0.26
        gaps.append(np.hypot(max(along, 0.0), max(across, 0.0))
                    + min(max(along, across), 0.0) - 0.25)
    assert member.s > robot_s  # they did pass it
    assert min(gaps) > CLEARANCE - 0.15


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
