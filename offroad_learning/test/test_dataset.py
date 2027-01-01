"""Recorded episodes as training arrays: labels, the rows kept, refusals and the split."""

import json
import math

import numpy as np
import pytest

from offroad_learning.dataset import (MAX_LABEL_LAG, WARMUP, FeatureConfig, held_out,
                                      load, nearest, split)
from offroad_learning.features import observation_length
from offroad_learning.route_labels import POINTS, ROUTE, SPEED

N = 120
STRAIGHT = ((0.0, 0.0), (5.0, 0.0))     # odom: 5 m along x from the robot at the origin


def decision(time, speed=0.6, stand=False):
    """N recorded decisions (offroad_observation's plan columns), stamped `time`."""
    out = np.full((N, 9), np.nan)
    out[:, 0] = time
    out[:, 1:3] = 0.0
    out[:, 3] = 0.0 if stand else speed
    out[:, 4] = float(stand)
    return out


def recorded(xy):
    """A route (k, 2) as the recorder keeps it: (96, 2) every 0.25 m, NaN after its end,
    and its length."""
    xy = np.asarray(xy, dtype=float)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])
    at = np.arange(96) * 0.25
    at = at[at <= s[-1]]
    out = np.full((96, 2), np.nan)
    out[:len(at), 0], out[:len(at), 1] = np.interp(at, s, xy[:, 0]), np.interp(at, s, xy[:, 1])
    return out, s[-1]


def routes(plan, xy=STRAIGHT):
    """The recorder's route, length and stamp per row for the decisions `plan`: the
    route xy where it moves, none where it stands, stamped as the decision."""
    points, length = recorded(xy)
    route = np.repeat(points[None], N, axis=0)
    lengths = np.full(N, length)
    stands = plan[:, 4] > 0.5
    route[stands], lengths[stands] = np.nan, 0.0
    none = ~np.isfinite(plan[:, 0])
    route[none], lengths[none] = np.nan, np.nan
    return route, lengths, plan[:, 0].copy()


def write_episode(directory, name='S1_0', scenario='S1', seed=0, method='teacher_rpp',
                  start=2.0, plan=True, teacher_plan=None, time=None, path_length=10,
                  version=2, saved=True, pose=(0.0, 0.0, 0.0), route=STRAIGHT,
                  teacher_route=STRAIGHT):
    """A recording of N rows, 0.1 s apart unless `time` is given; the episode starts at
    `start`, so its warm-up ends in row (start + 5) * 10. The path runs along the
    robot's x axis from 3 m behind it. plan: True for decisions stamped with their rows,
    or an array; teacher_plan likewise, None for none. Each comes with its route (odom
    points), stamped the same."""
    directory.mkdir(parents=True, exist_ok=True)
    rows = np.arange(N)
    time = rows / 10.0 if time is None else time
    none = np.full((N, 9), np.nan)
    plan = decision(time) if plan is True else none if plan is None else plan
    teacher_plan = (decision(time) if teacher_plan is True else
                    none if teacher_plan is None else teacher_plan)
    own, own_length, own_time = routes(plan, route)
    shadow, shadow_length, shadow_time = routes(teacher_plan, teacher_route)
    robot_pose = np.zeros((N, 6))
    robot_pose[:, 0], robot_pose[:, 1], robot_pose[:, 5] = pose
    obs = np.zeros((N, observation_length(3)), dtype=np.float32)
    obs[:, 0] = rows                                  # linear velocity marks the row
    path = np.full((N, 64, 2), np.nan, dtype=np.float32)
    path[:, :path_length, 0] = np.arange(path_length) - 3.0
    path[:, :path_length, 1] = 0.0
    lengths = np.full(N, path_length)
    np.savez(directory / f'{name}.npz', time=time,
             vector=obs, leader_path=path, leader_path_length=lengths,
             plan=plan, teacher_plan=teacher_plan, robot_pose=robot_pose,
             route=own, route_length=own_length, route_time=own_time,
             teacher_route=shadow, teacher_route_length=shadow_length,
             teacher_route_time=shadow_time,
             episode_start=np.asarray(start), scenario=np.asarray(scenario),
             seed=np.asarray(seed), vector_version=np.asarray(version))
    (directory / f'{name}.json').write_text(json.dumps(
        {'scenario': scenario, 'seed': seed, 'method': method, 'saved': saved}))


def points(label):
    return label[ROUTE].reshape(POINTS, 2)


def test_the_warm_up_is_the_teams():
    from offroad_team.team import WARMUP as TEAM_WARMUP
    assert WARMUP == TEAM_WARMUP


def test_rows_after_the_warm_up_with_the_teachers_route(tmp_path):
    write_episode(tmp_path)
    data = load([tmp_path])
    first = int((2.0 + WARMUP) * 10)                  # row 70
    assert list(data.row) == list(range(first, N))
    assert data.excluded['warm_up'] == first
    assert data.vector[0, 0] == first                 # the row's own observation
    # 15 points evenly along the 5 m, the robot's own place left out; the speed limit.
    expected = np.column_stack([np.arange(1, POINTS + 1) * 5.0 / POINTS, np.zeros(POINTS)])
    assert points(data.label[0]) == pytest.approx(expected, abs=1e-6)
    assert data.label[0, SPEED] == pytest.approx(0.6)
    assert not data.stand.any() and data.label_lag == pytest.approx(np.zeros(len(data)))
    assert data.grid.dtype == np.float16 and data.grid.shape == (N - first, 2, 16, 16)
    assert data.vector.shape == (N - first, 151)
    assert data.label.shape == (N - first, 2 * POINTS + 1)


def test_the_route_in_the_robots_frame_to_its_recorded_length(tmp_path):
    # The robot at (10, 20) facing +y; the route to 4 m ahead of it and 1 m to its left,
    # 4.12 m long: the recorder kept it to 4.0 m, the label extends it to its end.
    write_episode(tmp_path, pose=(10.0, 20.0, math.pi / 2), route=((10.0, 20.0), (9.0, 24.0)))
    assert points(load([tmp_path]).label[0])[-1] == pytest.approx([4.0, 1.0], abs=1e-6)


def test_standing_still(tmp_path):
    write_episode(tmp_path, plan=decision(np.arange(N) / 10.0, stand=True))
    data = load([tmp_path])
    assert data.stand.all() and data.label[0, SPEED] == 0.0
    assert np.isnan(data.label[:, ROUTE]).all()


def test_a_moving_route_too_short_to_keep_its_direction_is_left_out(tmp_path):
    write_episode(tmp_path, route=((0.0, 0.0), (0.2, 0.0)))
    write_episode(tmp_path, name='S1_1', seed=1)
    data = load([tmp_path])
    assert data.excluded['short_route'] == N - 70 and set(data.seed) == {1}


def test_the_route_nearest_in_time_from_the_next_row(tmp_path):
    time = np.arange(N) / 10.0
    late = decision(time - 0.1)                   # each arrives a row after its time
    late[:, 3] = (np.arange(N) - 1.0) / 1000.0    # its speed marks the row it is for
    write_episode(tmp_path, plan=late)
    data = load([tmp_path])
    inner = data.row < N - 1                      # the last row has no next one
    assert data.label[inner, SPEED] == pytest.approx(data.row[inner] / 1000.0)
    assert np.abs(data.label_lag[inner]).max() < 1e-6


def test_rows_with_no_route_near_in_time_are_left_out(tmp_path):
    time = np.arange(N) / 10.0
    stamps = time.copy()
    stamps[100:102] += 0.3                        # row 100's own and next are far off
    write_episode(tmp_path, plan=decision(stamps))
    data = load([tmp_path])
    assert data.excluded['label_time'] == 1 and 100 not in data.row
    assert np.abs(data.label_lag).max() <= MAX_LABEL_LAG


def test_a_route_a_tick_away_is_kept():
    time = np.arange(N) / 10.0
    stamps = time.copy()
    stamps[50] = np.nan                           # no route at row 50's time
    _, lag = nearest(time, stamps)
    assert lag[50] == pytest.approx(0.1) and lag[50] <= MAX_LABEL_LAG


def test_an_episode_whose_timing_changed_is_refused(tmp_path):
    write_episode(tmp_path, plan=decision(np.arange(N) / 10.0 - 0.3))
    with pytest.raises(ValueError, match='timing'):
        load([tmp_path / ''])
    write_episode(tmp_path / 'b', plan=decision(np.arange(N) / 10.0 + 0.05))
    with pytest.raises(ValueError, match='median'):
        load([tmp_path / 'b'])


def test_a_recording_without_routes_is_refused(tmp_path):
    write_episode(tmp_path)
    rec = dict(np.load(tmp_path / 'S1_0.npz'))
    del rec['teacher_route']
    np.savez(tmp_path / 'S1_0.npz', **rec)
    with pytest.raises(ValueError, match='no routes'):
        load([tmp_path])


def test_the_shadow_teachers_route_comes_first(tmp_path):
    shadow = decision(np.arange(N) / 10.0, speed=0.9)
    write_episode(tmp_path, method='baseline_rpp', teacher_plan=shadow,
                  teacher_route=((0.0, 0.0), (3.0, -3.0)))
    label = load([tmp_path]).label[0]
    assert points(label)[-1] == pytest.approx([3.0, -3.0], abs=1e-6)
    assert label[SPEED] == pytest.approx(0.9)


def test_another_methods_route_is_no_label(tmp_path):
    write_episode(tmp_path, name='S1_0', method='baseline_rpp')
    write_episode(tmp_path, name='S1_1', seed=1)
    data = load([tmp_path])
    assert set(data.seed) == {1}
    assert data.excluded['no_label'] == N - 70


def test_rows_without_a_path_are_left_out(tmp_path):
    write_episode(tmp_path, path_length=1)
    write_episode(tmp_path, name='S1_1', seed=1)
    assert load([tmp_path]).excluded['no_path'] == N - 70


def test_rows_whose_frames_span_too_long_are_left_out(tmp_path):
    time = np.arange(N) / 10.0
    time[90:] += 0.5                                  # the simulation fell behind once
    write_episode(tmp_path, time=time, start=0.0)
    data = load([tmp_path])
    # Frames reach 20 rows back: rows 90 to 109 span 2.5 s.
    assert data.excluded['span'] == 20
    assert 95 not in data.row and 110 in data.row and 89 in data.row


def test_the_evaluations_episodes_are_refused(tmp_path):
    write_episode(tmp_path / 'a', seed=100000)
    with pytest.raises(ValueError, match='evaluation only'):
        load([tmp_path / 'a'])
    write_episode(tmp_path / 'b', scenario='S7')
    with pytest.raises(ValueError, match='evaluation only'):
        load([tmp_path / 'b'])


def test_another_observation_version_is_refused(tmp_path):
    write_episode(tmp_path, version=1)
    with pytest.raises(ValueError, match='version 1'):
        load([tmp_path])


def test_episodes_not_saved_are_skipped(tmp_path):
    write_episode(tmp_path, name='S1_0', saved=False)
    write_episode(tmp_path, name='S1_1', seed=1)
    assert [e['seed'] for e in load([tmp_path]).episodes] == [1]


def test_split_by_seed(tmp_path):
    for scenario in ('S1', 'S2'):
        for seed in (0, 1, 9000, 9004):
            write_episode(tmp_path, name=f'{scenario}_{seed}', scenario=scenario,
                          seed=seed)
    train, validation = split(load([tmp_path]))
    assert set(train.seed) == {0, 1} and set(validation.seed) == {9000, 9004}
    assert 9010 in split.__defaults__[0] and 9999 in split.__defaults__[0]
    assert len(train) + len(validation) == 8 * (N - 70)
    assert set(validation.scenario) == {'S1', 'S2'}


def test_held_out_takes_each_dagger_rounds_last_seed(tmp_path):
    for seed in (0, 16, 1000, 1016, 2015, 2016, 9000):
        write_episode(tmp_path, name=f'S1_{seed}', seed=seed)
    train, validation = split(load([tmp_path]))
    train, selection = held_out(train)
    assert set(selection.seed) == {1016, 2016}
    assert set(train.seed) == {0, 16, 1000, 2015}
    assert not len(held_out(validation)[1])


def test_another_config_changes_the_rows_and_the_size(tmp_path):
    time = np.arange(N) / 10.0
    time[60:] += 0.15                                 # off by 7.5% of 2 s, 25% of 0.6 s
    write_episode(tmp_path, time=time, start=0.0)
    assert load([tmp_path]).excluded['span'] == 0
    data = load([tmp_path], FeatureConfig(frames=3, stride=3))
    assert data.vector.shape[1] == 4 + 3 * 17 + 31 * 2
    assert data.excluded['span'] == 6 and 60 not in data.row


def test_ego_frames_are_moved_by_the_recorded_poses(tmp_path):
    # The robot drives along x at 0.5 m/s; the leader is seen where the robot is, so in
    # odom it is where the robot was: each frame 0.25 m farther behind (ADR 0028).
    rows = np.arange(N)
    write_episode(tmp_path, pose=(rows * 0.05, np.zeros(N), np.zeros(N)))
    plain = load([tmp_path])
    moved = load([tmp_path], FeatureConfig(ego_frames=True))
    assert (moved.row == plain.row).all()
    leader = moved.vector[:, 4:89].reshape(-1, 5, 17)[:, :, :2]
    assert leader[:, :, 0] == pytest.approx(np.tile(-0.25 * np.arange(5), (len(moved), 1)))
    assert (leader[:, :, 1] == 0).all()
    assert (plain.vector[:, 4:89].reshape(-1, 5, 17)[:, :, :2] == 0).all()   # as seen
