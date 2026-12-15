"""Recorded episodes as training arrays: labels, the rows kept, refusals and the split."""

import json

import numpy as np
import pytest

from offroad_learning.dataset import (LIMITS, WARMUP, FeatureConfig, held_out, load,
                                      scale, split, to_command)
from offroad_learning.features import observation_length

N = 120


def write_episode(directory, name='S1_0', scenario='S1', seed=0, method='teacher_rpp',
                  start=2.0, cmd_raw=(0.5, 0.2), teacher_cmd=(np.nan, np.nan),
                  time=None, path_length=10, version=2, saved=True):
    """A recording of N rows, 0.1 s apart unless `time` is given; the episode starts at
    `start`, so its warm-up ends in row (start + 5) * 10."""
    directory.mkdir(parents=True, exist_ok=True)
    rows = np.arange(N)
    obs = np.zeros((N, observation_length(3)), dtype=np.float32)
    obs[:, 0] = rows                                  # linear velocity marks the row
    path = np.full((N, 64, 2), np.nan, dtype=np.float32)
    path[:, :path_length, 0] = np.arange(path_length) - 3.0
    path[:, :path_length, 1] = 0.0
    lengths = np.full(N, path_length)
    np.savez(directory / f'{name}.npz', time=rows / 10.0 if time is None else time,
             vector=obs, leader_path=path, leader_path_length=lengths,
             cmd_raw=np.tile(cmd_raw, (N, 1)), teacher_cmd=np.tile(teacher_cmd, (N, 1)),
             episode_start=np.asarray(start), scenario=np.asarray(scenario),
             seed=np.asarray(seed), vector_version=np.asarray(version))
    (directory / f'{name}.json').write_text(json.dumps(
        {'scenario': scenario, 'seed': seed, 'method': method, 'saved': saved}))


def test_the_warm_up_is_the_teams():
    from offroad_team.team import WARMUP as TEAM_WARMUP
    assert WARMUP == TEAM_WARMUP


def test_labels_are_clipped_and_scaled_to_minus_one_one():
    assert scale(LIMITS.T) == pytest.approx(np.array([[-1, -1], [1, 1]]))
    assert scale(np.array([2.0, -9.0])) == pytest.approx([1.0, -1.0])
    assert scale(np.array([0.25, 0.0])) == pytest.approx([0.0, 0.0])
    command = np.array([[0.7, -0.4], [-0.2, 1.1]])
    assert to_command(scale(command)) == pytest.approx(command)


def test_rows_after_the_warm_up_with_the_teachers_command(tmp_path):
    write_episode(tmp_path)
    data = load([tmp_path])
    first = int((2.0 + WARMUP) * 10)                  # row 70
    assert list(data.row) == list(range(first, N))
    assert data.excluded['warm_up'] == first
    assert data.vector[0, 0] == first                 # the row's own observation
    assert data.label[0] == pytest.approx(scale(np.array([0.5, 0.2])))
    assert data.grid.dtype == np.float16 and data.grid.shape == (N - first, 2, 16, 16)
    assert data.vector.shape == (N - first, 151)


def test_the_shadow_command_comes_first(tmp_path):
    write_episode(tmp_path, method='baseline_rpp', teacher_cmd=(0.3, -0.5))
    assert load([tmp_path]).label[0] == pytest.approx(scale(np.array([0.3, -0.5])))


def test_another_methods_command_is_no_label(tmp_path):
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
