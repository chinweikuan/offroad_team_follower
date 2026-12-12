"""The rule program on hand-made situations, on a straight path along x."""

import math

import pytest
from offroad_team.team import State

from offroad_follower.constraints import (PASS_CLEAR, PASS_ROOM, PASS_SPEED, SAFE_GAP,
                                          SLOW_GAIN, STANDOFF, YIELD_AHEAD, YIELD_CLEAR,
                                          YIELD_SPEED)
from offroad_follower.leader_mode import Mode
from offroad_follower.path import Breadcrumbs
from offroad_follower.rules import BACK_SPEED, MAX_SPEED, NEAR_GAP, RuleProgram
from offroad_follower.view import PersonView, View

BODY = 0.35 + 0.25  # m between centers and bodies, a person straight ahead


def view(leader_x=15.0, leader_v=0.6, state=State.WALKING, members=(), robot=(0.0, 0.0, 0.0)):
    path = Breadcrumbs((-50.0, 0.0), (100.0, 0.0))
    leader = PersonView(0, leader_x, 0.0, leader_v, 0.0, state)
    return View(0.0, robot, path, leader, tuple(members))


def step(v):
    return RuleProgram().step(v)


def s(plan):
    return plan.target_s - 50.0  # the path starts 50 m behind the robot


def test_follows_15_m_behind():
    plan = step(view())
    assert plan.mode == Mode.FOLLOW
    assert plan.speed == pytest.approx(0.6)
    assert s(plan) == pytest.approx(15.0 - NEAR_GAP)


def test_catches_up_and_falls_back():
    assert step(view(leader_x=25.0)).speed == pytest.approx(MAX_SPEED)
    near = step(view(leader_x=8.0))
    assert near.speed == 0.0 and s(near) == pytest.approx(0.0)  # never backs up to follow


def test_stops_with_the_leader():
    plan = step(view(leader_v=0.0, state=State.STOPPED))
    assert (plan.mode, plan.speed, s(plan)) == (Mode.STOP, 0.0, pytest.approx(0.0))
    plan = step(view(leader_v=0.0, state=State.WAITING))
    assert (plan.mode, plan.speed) == (Mode.STOP, 0.0)


def test_closes_to_20_m_before_stopping():
    plan = step(view(leader_x=25.0, leader_v=0.0, state=State.STOPPED))
    assert plan.speed == MAX_SPEED and s(plan) == pytest.approx(5.0)


def test_waits_for_a_leader_walking_back():
    plan = step(view(leader_x=12.0, leader_v=-0.6, state=State.BACKTRACKING))
    assert (plan.mode, plan.speed) == (Mode.WAIT, 0.0)


def test_the_baseline_starts_stopped():
    plan = step(view(leader_v=0.0, state=None))
    assert (plan.mode, plan.speed) == (Mode.STOP, 0.0)


def test_slows_closing_on_someone_and_stops_1_5_m_away():
    gap = 1.9
    plan = step(view(members=[PersonView(1, gap + BODY, 0.0)]))
    assert plan.speed == pytest.approx(SLOW_GAIN * (gap - SAFE_GAP))
    assert plan.reasons[-1] == 'safety: member 1 at 1.90 m'
    assert step(view(members=[PersonView(1, 1.5 + BODY, 0.0)])).speed == 0.0


def test_moving_away_from_someone_is_not_limited():
    plan = step(view(members=[PersonView(2, -1.0 - BODY, 0.0)]))
    assert plan.speed == pytest.approx(0.6)


def test_does_not_pass_between_two_close_people():
    pair = [PersonView(1, 6.0, 1.2), PersonView(2, 6.0, -1.2)]
    plan = step(view(members=pair))
    assert s(plan) == pytest.approx(6.0 - STANDOFF)
    assert 'not passing between member 1, member 2' in plan.reasons
    # One on the path, one beside it: the robot would go around one of them.
    plan = step(view(members=[PersonView(1, 6.0, 0.0), PersonView(2, 7.0, 1.5)]))
    assert s(plan) == pytest.approx(6.0 - STANDOFF)


def test_may_pass_a_pair_on_one_side_or_far_apart():
    same_side = [PersonView(1, 6.0, 1.0), PersonView(2, 7.0, 2.5)]
    apart = [PersonView(1, 6.0, 1.6), PersonView(2, 6.0, -1.6)]  # 3.2 m
    for members in (same_side, apart):
        assert s(step(view(members=members))) == pytest.approx(5.0)


def test_blocking_someone_ahead_even_standing_stands():
    # A member ahead walks back toward the leader behind the robot (as when the leader
    # has passed it walking back): the robot stands and they walk around it.
    member = PersonView(1, 2.5, 0.0, -1.0, 0.0, State.WALKING)
    plan = step(view(leader_x=-6.0, leader_v=0.0, state=State.STOPPED, members=[member]))
    assert plan.speed == 0.0 and plan.offset == 0.0
    assert plan.reasons[-1] == 'not blocking: member 1, blocked even standing'


def test_keeping_ahead_of_an_overtaking_member_does_not_block_them():
    # Following, the same member makes the robot keep ahead at their speed.
    member = PersonView(1, -2.5, 0.0, 1.0, 0.0, State.OVERTAKING)
    plan = step(view(members=[member]))
    assert plan.speed == MAX_SPEED
    assert plan.reasons[-1].startswith('team position: member 1')


def test_slows_to_let_a_member_cut_across_ahead():
    # Catching up at full speed, while a member cuts across toward the leader from 3 m to
    # the right: at half speed the member crosses ahead in time.
    member = PersonView(1, 1.5, -3.0, 0.74, 0.68, State.OVERTAKING)
    plan = step(view(leader_x=25.0, members=[member]))
    assert plan.speed == pytest.approx(MAX_SPEED / 2.0)
    assert plan.reasons[-1] == 'not blocking: member 1, 0.50 m/s'


def test_a_member_not_heading_for_the_leader_is_not_blocked():
    member = PersonView(1, -2.5, 0.0, -1.0, 0.0, State.WALKING)  # walking away
    assert step(view(members=[member])).speed == pytest.approx(0.6)


def test_safety_comes_before_the_distance_to_the_leader():
    # The leader stopped 25 m ahead, someone 2 m ahead of the robot.
    plan = step(view(leader_x=25.0, leader_v=0.0, state=State.STOPPED,
                     members=[PersonView(1, 2.0 + BODY, 0.3)]))
    assert plan.speed < 0.3
    assert plan.reasons[0].startswith('leader stopped: closing in')
    assert plan.reasons[-1].startswith('safety')


def test_heading_along_a_turned_robot_uses_the_path():
    # The robot faces sideways; the plan still moves along the path.
    plan = step(view(robot=(0.0, 0.0, math.pi / 2)))
    assert plan.speed == pytest.approx(0.6)


def test_keeps_ahead_of_someone_closing_in_from_behind():
    # 7 m behind and gaining: the set point moves a sixth of the way to 10 m.
    member = PersonView(1, -7.0, 0.0, 0.8, 0.0, State.WALKING)
    plan = step(view(members=[member]))
    assert plan.speed == pytest.approx(0.6 + 0.2 * (15.0 - (15.0 - 5.0 / 6.0)))
    assert plan.reasons[-1] == 'team position: member 1 7.0 m behind, set point 14.2 m'
    # 2 m behind: all the way to 10 m.
    member = PersonView(1, -2.0, 0.0, 0.8, 0.0, None)
    assert step(view(members=[member])).speed == pytest.approx(MAX_SPEED)


def test_the_pull_grows_with_how_fast_they_gain():
    # 5 m behind, half way to 10 m when gaining fully; gaining 0.075 m/s on the plan's
    # 0.6, half of that; at the robot's pace, nothing.
    member = PersonView(1, -5.0, 0.0, 0.675, 0.0, State.WALKING)
    plan = step(view(members=[member]))
    assert plan.reasons[-1] == 'team position: member 1 5.0 m behind, set point 13.7 m'
    assert plan.speed == pytest.approx(0.6 + 0.2 * 1.25)
    member = PersonView(1, -5.0, 0.0, 0.6, 0.0, State.WALKING)
    assert step(view(members=[member])).speed == pytest.approx(0.6)


def test_keeps_the_leaders_pace_with_someone_held_close_behind():
    # 13 m behind the leader: following slows to 0.2 m/s to open the gap; a member 2 m
    # behind walks at about that pace, held back. It keeps the leader's 0.6.
    member = PersonView(1, -2.0, 0.0, 0.25, 0.0, State.WALKING)
    plan = step(view(leader_x=13.0, members=[member]))
    assert plan.speed == pytest.approx(0.6)
    assert plan.reasons[-1] == "team position: member 1 2.0 m behind, keeping the leader's pace"
    # Farther behind: it slows, a little less for them.
    member = PersonView(1, -4.0, 0.0, 0.25, 0.0, State.WALKING)
    assert step(view(leader_x=13.0, members=[member])).speed < 0.5
    # Closer than 10 m to the leader: it does not keep pace for them.
    member = PersonView(1, -2.0, 0.0, 0.0, 0.0, State.WALKING)
    plan = step(view(leader_x=9.0, members=[member]))
    assert not any('pace' in r for r in plan.reasons)


def test_never_closer_than_10_m_to_the_leader_for_it():
    member = PersonView(1, -2.0, 0.0, 0.8, 0.0, State.WALKING)
    plan = step(view(leader_x=10.5, members=[member]))
    assert s(plan) == pytest.approx(0.5)


def test_someone_behind_resting_slower_or_far_does_not_count():
    for member in (PersonView(1, -3.0, 0.0, 0.8, 0.0, State.RESTING),
                   PersonView(1, -3.0, 0.0, 0.5, 0.0, State.WALKING),
                   PersonView(1, -9.0, 0.0, 0.8, 0.0, State.WALKING)):
        assert step(view(members=[member])).speed == pytest.approx(0.6)


def test_not_while_the_leader_stands():
    # The robot does not drive on to keep ahead; it yields to them instead.
    member = PersonView(1, -3.0, 0.0, 0.8, 0.0, State.WALKING)
    plan = step(view(leader_v=0.0, state=State.STOPPED, members=[member]))
    assert not any(r.startswith('team position') for r in plan.reasons)
    assert plan.reasons[-1].startswith('yielding to member 1')


def test_yields_to_someone_coming_from_behind_and_returns():
    program = RuleProgram()
    stopped = dict(leader_v=0.0, state=State.STOPPED)
    member = PersonView(1, -3.0, 0.0, 1.0, 0.0, State.OVERTAKING)  # right behind
    plan = program.step(view(members=[member], **stopped))
    assert plan.offset == pytest.approx(YIELD_CLEAR)  # toward the center: here, left
    assert (plan.speed, s(plan)) == (YIELD_SPEED, pytest.approx(YIELD_AHEAD))
    assert plan.reasons[-1] == 'yielding to member 1: +2.1 m to the side'
    # Still yielding once out of their way, until they are 2 m past.
    beside = PersonView(1, 0.0, 0.0, 1.0, 0.0, State.OVERTAKING)
    side = (0.0, YIELD_CLEAR, 0.0)
    assert program.step(view(members=[beside], robot=side, **stopped)).offset > 0.0
    past = PersonView(1, 2.5, 0.0, 1.0, 0.0, State.OVERTAKING)
    plan = program.step(view(members=[past], robot=side, **stopped))
    assert (plan.offset, plan.speed) == (0.0, 0.0)


def test_does_not_cut_over_for_someone_already_close_behind():
    # 1.5 m behind, body to body: they are stepping around; cutting over would turn into
    # them. Standing, the robot stands; driving on, it does not stop in front of them.
    member = PersonView(1, -1.5 - BODY, 0.0, 1.0, 0.0, State.OVERTAKING)
    plan = step(view(leader_v=0.0, state=State.STOPPED, members=[member]))
    assert (plan.speed, plan.offset) == (0.0, 0.0)
    assert plan.reasons[-1] == 'not blocking: member 1 1.5 m behind, not cutting over'
    member = PersonView(1, -1.5 - BODY, 0.0, 1.0, 0.0, State.WALKING)
    plan = step(view(leader_x=25.0, members=[member]))
    assert plan.offset == 0.0 and plan.speed > 0.5


def test_yields_away_from_the_side_they_come_on():
    member = PersonView(1, -3.0, 0.5, 1.0, 0.0, State.OVERTAKING)
    plan = step(view(leader_v=0.0, state=State.STOPPED, members=[member]))
    assert plan.offset == pytest.approx(0.5 - YIELD_CLEAR)


def test_backs_away_from_a_leader_walking_back():
    plan = step(view(leader_x=1.8, leader_v=-0.6, state=State.BACKTRACKING))
    assert plan.speed == BACK_SPEED and s(plan) == pytest.approx(1.8 - STANDOFF)
    # Not into someone behind.
    behind = PersonView(2, -1.5 - BODY, 0.0)
    plan = step(view(leader_x=1.8, leader_v=-0.6, state=State.BACKTRACKING, members=[behind]))
    assert plan.speed == 0.0


def resting(x, y=0.0, pid=1):
    return PersonView(pid, x, y, 0.0, 0.0, State.RESTING)


def test_passes_a_member_resting_on_the_path():
    plan = step(view(members=[resting(5.5, 0.3)]))
    assert plan.offset == pytest.approx(0.3 - PASS_CLEAR)  # away from their side
    assert plan.speed <= PASS_SPEED
    assert 'passing member 1 resting: -2.2 m to the side' in plan.reasons
    # Right on the path: on the robot's side.
    plan = step(view(members=[resting(5.5)], robot=(0.0, -0.3, 0.0)))
    assert plan.offset == pytest.approx(-PASS_CLEAR)


def test_keeps_moving_alongside_them_and_returns_once_past():
    program = RuleProgram()
    member = resting(5.5)
    assert program.step(view(members=[member])).offset == pytest.approx(PASS_CLEAR)
    side = PASS_CLEAR
    for x in (3.0, 5.5, 7.0):  # cutting over, alongside, just past
        plan = program.step(view(leader_x=15.0 + x, members=[member], robot=(x, side, 0.0)))
        assert plan.offset == pytest.approx(PASS_CLEAR) and plan.speed > 0.1, x
    plan = program.step(view(leader_x=23.0, members=[member], robot=(8.0, side, 0.0)))
    assert plan.offset == 0.0  # 2.5 m past: back to the path


def test_waits_for_someone_resting_beside_others_and_never_passes_the_leader():
    pair = [resting(4.0), PersonView(2, 6.0, 0.5, 0.0, 0.0, State.WALKING)]
    plan = step(view(members=pair))
    assert plan.offset == 0.0
    assert not any(r.startswith('passing') for r in plan.reasons)
    plan = step(view(leader_x=4.0, leader_v=0.0, state=State.RESTING))
    assert plan.offset == 0.0


def test_does_not_pass_someone_far_beside_the_path_or_far_ahead():
    for member in (resting(5.5, PASS_CLEAR + 0.1), resting(9.0)):
        assert step(view(members=[member])).offset == 0.0


def test_passes_closing_in_on_a_stopped_leader_but_lets_someone_coming_go_first():
    plan = step(view(leader_x=30.0, leader_v=0.0, state=State.WAITING,
                     members=[resting(5.5, 0.3)]))
    assert plan.mode == Mode.STOP and plan.offset == pytest.approx(0.3 - PASS_CLEAR)
    # Someone coming: they go first; the robot waits PASS_ROOM behind the resting member.
    coming = PersonView(2, -3.0, 0.0, 0.8, 0.0, State.WALKING)
    plan = step(view(members=[resting(7.0, 0.3), coming]))
    assert plan.offset == 0.0 and s(plan) == pytest.approx(7.0 - PASS_ROOM)
    assert any(r.startswith('waiting to pass member 1: member 2 coming') for r in plan.reasons)


def test_backs_up_for_room_to_pass():
    plan = step(view(members=[resting(2.5)]))
    assert s(plan) == pytest.approx(2.5 - PASS_ROOM) and plan.speed <= PASS_SPEED
    assert plan.offset == 0.0
    assert 'backing up to pass member 1 resting' in plan.reasons


def test_yielding_stands_while_someone_passes_beside():
    program = RuleProgram()
    stopped = dict(leader_v=0.0, state=State.STOPPED)
    behind = PersonView(2, -3.0, 0.0, 1.0, 0.0, State.OVERTAKING)  # right behind
    plan = program.step(view(members=[behind], **stopped))
    assert plan.reasons[-1].startswith('yielding to member 2')
    # Then member 1 comes alongside, 1.1 m to the left: it stands, still yielding.
    beside = PersonView(1, -0.2, 1.1, 1.0, 0.0, State.OVERTAKING)
    plan = program.step(view(members=[behind, beside], **stopped))
    assert plan.speed == 0.0
    assert 'not blocking: member 1 passing beside, standing' in plan.reasons
    assert any(r.startswith('yielding to member 2') for r in plan.reasons)


def test_stands_for_someone_passing_beside_and_does_not_keep_ahead_of_them():
    member = PersonView(1, -0.5, 1.1, 1.0, 0.0, State.OVERTAKING)  # 1.1 m to the left
    plan = step(view(members=[member]))
    assert plan.speed == 0.0 and plan.offset == 0.0
    assert 'not blocking: member 1 passing beside, standing' in plan.reasons
    assert not any(r.startswith('team position') for r in plan.reasons)
    # Still behind it, as far aside, overtaking: passing beside all the same.
    member = PersonView(1, -1.5, 1.1, 1.0, 0.0, State.WALKING)
    plan = step(view(members=[member]))
    assert 'not blocking: member 1 passing beside, standing' in plan.reasons
    # Behind it at about its pace: someone behind, whom it keeps ahead of.
    member = PersonView(1, -1.5, 1.1, 0.75, 0.0, State.WALKING)
    plan = step(view(members=[member]))
    assert not any('passing beside' in r for r in plan.reasons)
    assert plan.reasons[-1].startswith('team position: member 1')
    # Right behind it, on its line: the plan stands (not cutting over, not slowing).
    behind = PersonView(1, -1.5 - BODY, 0.0, 0.6, 0.0, State.WALKING)
    assert step(view(leader_x=25.0, members=[behind])).speed > 0.5
