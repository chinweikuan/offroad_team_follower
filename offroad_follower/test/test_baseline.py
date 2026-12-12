"""The baseline's inputs: memory of people out of sight, judging rest, the View."""

import math

import pytest
from offroad_team.team import LEADER_ID, State

from offroad_follower.baseline import REST_TIME, BaselineInputs, PeopleMemory, RestJudge
from offroad_follower.path import Breadcrumbs
from offroad_follower.tracks import Tracks

DT = 0.1


def test_out_of_sight_walking_moves_with_the_path_and_standing_stays():
    path = Breadcrumbs((-20.0, 0.0), (10.0, 0.0))
    memory = PeopleMemory(memory_time=30.0)
    memory.update(0.0, {1: (5.0, 0.5, 0.6, 0.0), 2: (-3.0, 0.0, 0.0, 0.0)}, path, 30.0)
    for k in range(1, 41):
        path.add(10.0 + 0.1 * k, 0.0)  # the leader walks on 4 m
    people = memory.people(4.0, path, 34.0, team_speed=0.5)
    assert people[1] == pytest.approx((9.0, 0.5, 0.5, 0.0))
    assert people[2] == (-3.0, 0.0, 0.0, 0.0)


def test_forgotten_after_the_memory_and_at_once_without_one():
    path = Breadcrumbs((-20.0, 0.0), (10.0, 0.0))
    memory = PeopleMemory(memory_time=30.0)
    memory.update(0.0, {1: (0.0, 0.0, 0.0, 0.0)}, path, 30.0)
    memory.update(30.1, {}, path, 30.0)
    assert memory.people(30.1, path, 30.0, 0.0) == {}
    none = PeopleMemory(memory_time=0.0)
    none.update(0.0, {1: (0.0, 0.0, 0.0, 0.0)}, path, 30.0)
    assert 1 in none.people(0.0, path, 30.0, 0.0)
    assert none.people(DT, path, 30.0, 0.0) == {}


def test_remembered_behind_the_path_start_is_left_out():
    path = Breadcrumbs((-20.0, 0.0), (10.0, 0.0))
    memory = PeopleMemory()
    memory.update(0.0, {1: (-15.0, 0.0, 0.0, 0.0)}, path, 30.0)
    path.cut(0.0 + 20.0)  # the robot at x = 0: the path now starts 10 m behind it
    assert memory.people(1.0, path, 30.0, 0.0) == {}


def test_seen_again_replaces_the_memory():
    path = Breadcrumbs((-20.0, 0.0), (10.0, 0.0))
    memory = PeopleMemory()
    memory.update(0.0, {1: (0.0, 0.0, 1.0, 0.0)}, path, 30.0)
    memory.update(5.0, {1: (2.0, 1.0, 0.0, 0.0)}, path, 30.0)
    assert memory.people(5.0, path, 30.0, 0.0)[1] == (2.0, 1.0, 0.0, 0.0)


def test_the_team_pace_is_smooth_though_the_path_grows_in_steps():
    inputs = BaselineInputs()
    robot = (0.0, 0.0, 0.0)
    paces = []
    for k in range(60):  # the leader at 0.55 m/s: breadcrumbs every 1 m or more
        inputs.view(k * DT, robot, (15.0 + 0.055 * k, 0.0), {})
        paces.append(inputs._team_speed(k * DT))
    assert paces[-20:] == pytest.approx([0.55] * 20, abs=0.01)


def test_a_velocity_spans_a_short_gap_out_of_sight():
    tracks = Tracks(keep=30.0)
    for k in range(11):
        tracks.update(k * DT, {1: (0.5 * k * DT, 0.0)})
    tracks.update(1.5, {})
    tracks.update(2.0, {1: (1.0, 0.0)})
    assert tracks.velocity(1) == pytest.approx([0.5, 0.0])
    forgetful = Tracks()
    forgetful.update(0.0, {1: (0.0, 0.0)})
    forgetful.update(DT, {})
    forgetful.update(2 * DT, {1: (0.1, 0.0)})
    assert forgetful.velocity(1) == pytest.approx([0.0, 0.0])


def judge(speeds, left_behind):
    rest = RestJudge()
    return [rest.update(k * DT, 1, v, w) for k, (v, w) in enumerate(zip(speeds, left_behind))]


def test_standing_while_left_behind_is_resting_until_walking_again():
    n = int(REST_TIME / DT)
    out = judge([0.0] * (n + 1) + [0.0] * 50 + [0.5], [True] * (n + 1) + [False] * 50 + [False])
    assert not out[n - 1] and out[n]
    assert all(out[n:-1])  # still resting once the leader stops to wait for them
    assert not out[-1]


def test_standing_with_nobody_walking_away_is_not_resting():
    assert not any(judge([0.0] * 100, [False] * 100))


def test_the_view_from_the_beacon_and_the_detections():
    inputs = BaselineInputs(memory_time=30.0)
    robot = (0.0, 0.0, 0.0)
    view = inputs.view(0.0, robot, (15.0, 0.0), {1: (5.0, 0.0), 2: (-2.5, 0.0)})
    assert view.leader.id == LEADER_ID and view.leader.state is None
    # Someone behind the robot at the start projects behind it.
    s_robot = view.path.project(0.0, 0.0)[0]
    assert view.path.project(-2.5, 0.0)[0] == pytest.approx(s_robot - 2.5)
    # Member 2 drops out of sight behind: still in the view, remembered.
    for k in range(1, 20):
        view = inputs.view(k * DT, robot, (15.0 + 0.6 * k * DT, 0.0), {1: (5.0, 0.0)})
    assert [p.id for p in view.members] == [1, 2]


def test_the_first_path_goes_through_the_team_in_order():
    # The trail bends: a member stands 1 m to the left of the line to the leader, another
    # behind the robot.
    robot = (0.0, 0.0, 0.0)
    view = BaselineInputs().view(0.0, robot, (10.0, 0.0), {1: (5.0, 1.0), 2: (-2.5, -0.5)})
    s1, d1 = view.path.project(5.0, 1.0)
    assert d1 == pytest.approx(0.0, abs=1e-6)
    s0 = view.path.project(0.0, 0.0)[0]
    assert s1 - s0 == pytest.approx(math.hypot(5.0, 1.0))
    assert s0 - view.path.project(-2.5, -0.5)[0] == pytest.approx(math.hypot(2.5, 0.5))
    assert s0 - view.path.start >= 10.0  # carried back past the last one


def test_a_member_standing_ahead_while_the_leader_walks_is_resting():
    inputs = BaselineInputs()
    robot = (0.0, 0.0, 0.0)
    for k in range(int((REST_TIME + 1.5) / DT)):
        view = inputs.view(k * DT, robot, (15.0 + 0.6 * k * DT, 0.0), {1: (5.0, 0.0)})
    assert view.members[0].state == State.RESTING


def stand(inputs, members, leader, steps, robot=(0.0, 0.0, 0.0)):
    """members: id -> (x, y) standing still; leader: time -> (x, y)."""
    for k in range(steps):
        view = inputs.view(k * DT, robot, leader(k * DT), members)
    return {p.id: p.state for p in view.members}


def test_queueing_behind_a_member_who_stopped_is_not_resting():
    # Member 1 stands 4 m behind member 2, who stands too; the leader walks on.
    states = stand(BaselineInputs(), {1: (5.0, 0.0), 2: (9.0, 0.0)},
                   lambda t: (15.0 + 0.6 * t, 0.0), int((REST_TIME + 1.5) / DT))
    assert states[1] is None
    assert states[2] == State.RESTING  # the leader walks away from them


def test_waiting_for_a_leader_walking_back_is_not_resting():
    states = stand(BaselineInputs(), {1: (5.0, 0.0)}, lambda t: (15.0 - 0.6 * t, 0.0),
                   int((REST_TIME + 1.5) / DT))
    assert states[1] is None


def test_standing_behind_a_robot_that_stands_is_not_resting():
    # Member 1 stands 2 m behind the robot, which stands; the leader walks on.
    states = stand(BaselineInputs(), {1: (-2.0, 0.0)}, lambda t: (15.0 + 0.6 * t, 0.0),
                   int((REST_TIME + 1.5) / DT))
    assert states[1] is None
