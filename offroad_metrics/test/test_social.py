"""Social metrics on small hand-made episodes."""

import numpy as np
import pytest
from offroad_team.team import State

from offroad_metrics.episode import Episode
from offroad_metrics.social import blocking, blocking_events, passes_between, social_metrics

DT = 0.1


def episode(robot_xy, people, yaw=0.0, leader_state=State.WALKING):
    """robot_xy: (rows, 2); people: list of (rows, 2) or (2,) positions, the leader
    first."""
    robot_xy = np.asarray(robot_xy, dtype=float)
    n = len(robot_xy)
    xy = np.stack([np.broadcast_to(np.asarray(p, dtype=float), (n, 2)) for p in people], axis=1)
    m = xy.shape[1]
    pose = np.column_stack([robot_xy, np.broadcast_to(yaw, n)])
    return Episode(time=np.arange(n) * DT, robot_s=robot_xy[:, 0], robot_speed=np.zeros(n),
                   people_s=np.zeros((n, m)),
                   people_state=np.full((n, m), int(leader_state), dtype=np.uint8),
                   leader=0, robot_pose=pose, people_xy=xy,
                   filter_cause=np.zeros(n, dtype=np.uint8))


def line(start, end, rows):
    return np.linspace(start, end, rows)


# Passing between two people.

def test_driving_between_two_people_side_by_side_counts():
    robot = line([0.0, 0.0], [10.0, 0.0], 101)
    assert len(passes_between(episode(robot, [(5.0, 1.0), (5.0, -1.0)]))) == 1


def test_people_3_m_apart_or_more_are_not_close_together():
    robot = line([0.0, 0.0], [10.0, 0.0], 101)
    assert passes_between(episode(robot, [(5.0, 1.6), (5.0, -1.6)])) == []


def test_passing_outside_the_two_does_not_count():
    robot = line([0.0, 0.0], [10.0, 0.0], 101)
    assert passes_between(episode(robot, [(5.0, 1.0), (5.0, 2.5)])) == []


def test_walking_in_single_file_between_two_does_not_count():
    # Everyone walks along x at 0.6 m/s; the robot between two people 2.9 m apart,
    # weaving 5 cm left and right.
    rows = 200
    x = np.arange(rows) * DT * 0.6
    robot = np.column_stack([x, 0.05 * np.sin(np.arange(rows))])
    ahead = np.column_stack([x + 1.4, np.zeros(rows)])
    behind = np.column_stack([x - 1.5, np.zeros(rows)])
    assert passes_between(episode(robot, [ahead, behind])) == []


def test_someone_walking_past_a_standing_robot_does_not_count():
    # One stands left of the robot; the other walks past on its right, so the line
    # between them sweeps over the robot.
    walker = line([-2.5, -1.2], [2.5, -1.2], 101)
    assert passes_between(episode(np.zeros((101, 2)), [(0.0, 1.2), walker])) == []


def test_cutting_across_between_two_walking_people_counts():
    rows = 100
    x = np.arange(rows) * DT * 0.6
    left, right = np.column_stack([x, np.full(rows, 1.0)]), np.column_stack([x, np.full(rows, -1.0)])
    robot = np.column_stack([x + line(-1.0, 1.0, rows), line(-3.0, 3.0, rows)])
    assert len(passes_between(episode(robot, [left, right], yaw=np.pi / 2))) == 1


# Blocking.

def test_standing_in_someones_way_blocks_them():
    # A person walks at 0.6 m/s toward a standing robot, from 4 m to 0.6 m body to body.
    start, stop = 4.0 + 0.35 + 0.25, 0.6 + 0.35 + 0.25
    rows = int((start - stop) / 0.06) + 1
    person = np.r_[line([start, 0.0], [stop, 0.0], rows), np.tile([stop, 0.0], (30, 1))]
    ep = episode(np.zeros((len(person), 2)), [person])
    assert len(blocking_events(ep)) == 1


def walking_toward_standing_robot(rows=80):
    """Someone walks at 0.6 m/s along x toward a robot standing at the origin, from
    4.6 m to 1.2 m between centers, then stands."""
    walk = line([-4.6, 0.0], [-1.2, 0.0], 57)
    return np.r_[walk, np.tile([-1.2, 0.0], (rows - 57, 1))]


def test_a_member_heading_toward_the_leader_is_blocked():
    member = walking_toward_standing_robot()
    ep = episode(np.zeros((80, 2)), [(30.0, 0.0), member])  # the leader far ahead
    assert len(blocking_events(ep)) == 1


def test_a_member_not_heading_toward_the_leader_is_not():
    member = walking_toward_standing_robot()
    ep = episode(np.zeros((80, 2)), [(-30.0, 0.0), member])  # the leader behind them
    assert not blocking(ep).any()


def test_a_leader_walking_back_to_a_waiting_robot_is_not():
    leader = walking_toward_standing_robot()
    ep = episode(np.zeros((80, 2)), [leader], leader_state=State.BACKTRACKING)
    assert not blocking(ep).any()
    assert blocking(episode(np.zeros((80, 2)), [leader])).any()  # walking on: blocked


def test_walking_ahead_at_the_same_speed_does_not_block():
    # The person follows the robot 0.8 m behind, body to body, at the same speed.
    rows = 100
    x = np.arange(rows) * DT * 0.6
    robot = np.column_stack([x, np.zeros(rows)])
    person = np.column_stack([x - 0.8 - 0.35 - 0.25, np.zeros(rows)])
    assert not blocking(episode(robot, [person])).any()


def test_a_robot_behind_someone_does_not_block_them():
    rows = 100
    x = np.arange(rows) * DT * 0.6
    robot = np.column_stack([x, np.zeros(rows)])
    person = np.column_stack([x * 0.5 + 1.2, np.zeros(rows)])  # ahead, slower
    assert not blocking(episode(robot, [person])).any()


def test_blocking_that_flickers_is_one_event():
    # Blocked for 0.3 s, free for 0.5 s, over and over for 8 s: one event.
    ep = episode(np.zeros((80, 2)), [(5.0, 0.0)])
    flicker = np.zeros((80, 1), dtype=bool)
    for k in range(0, 80, 8):
        flicker[k:k + 3] = True
    assert len(blocking_events(ep, flicker)) == 1
    apart = np.zeros((80, 1), dtype=bool)
    apart[:20], apart[45:80] = True, True  # 2.4 s apart: two stretches, each over 1.9 s
    assert [t for t, _ in blocking_events(ep, apart)] == [pytest.approx(4.5)]


def test_short_blocking_is_not_an_event():
    # The person walks toward the standing robot, then steps aside after 2 s.
    rows = 40
    person = np.r_[line([3.5, 0.0], [2.3, 0.0], 20), line([2.3, 0.3], [2.3, 3.0], 20)]
    ep = episode(np.zeros((rows, 2)), [person])
    assert blocking(ep).any() and blocking_events(ep) == []
    assert social_metrics(ep)['blocking_s'] == pytest.approx(DT * blocking(ep).any(axis=1).sum())
