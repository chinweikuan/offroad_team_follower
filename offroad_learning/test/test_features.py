"""The network's input: layout, frames, the leader's path, and one code for both uses."""

import numpy as np
import pytest

from offroad_learning.features import (FeatureConfig, episode_features, features,
                                       frame_rows, grid, member_orders,
                                       observation_length, path_points, vector_size)

CONFIG = FeatureConfig()


def test_the_layout_is_the_observations():
    from offroad_observation import terrain_grid, vector
    from offroad_learning import features as f
    assert f.VERSION == vector.VERSION
    assert f.SIZE == terrain_grid.SIZE
    assert (f.SELF, f.LEADER, f.MEMBER) == (vector.SELF, vector.LEADER, vector.MEMBER)
    assert observation_length(3) == vector.length(3)


def test_the_default_sizes():
    offsets = CONFIG.path_offsets()
    assert (len(offsets), offsets[0], offsets[-1]) == (31, -5.0, 25.0)
    assert vector_size(CONFIG) == 4 + 5 * 17 + 31 * 2 == 151
    assert CONFIG.history() == 21


def test_the_config_round_trips():
    config = FeatureConfig(frames=3, stride=2, path_ahead=10.0)
    assert FeatureConfig.from_dict(config.to_dict()) == config


def test_frames_go_back_by_stride_and_hold_the_first_row():
    assert list(frame_rows(30, CONFIG)) == [30, 25, 20, 15, 10]
    assert list(frame_rows(12, CONFIG)) == [12, 7, 2, 0, 0]


def test_grid_cells_are_row_major_cost_then_seen():
    obs = np.zeros(observation_length(3), dtype=np.float32)
    start = 4 + 2 + 15
    obs[start:start + 256] = np.arange(256) / 256
    obs[start + 256:] = 1.0
    g = grid(obs)
    assert g.shape == (2, 16, 16)
    assert g[0, 3, 5] == pytest.approx((3 * 16 + 5) / 256)
    assert (g[1] == 1.0).all()


def test_path_points_from_the_robots_projection():
    # A straight path 2 m to the robot's left: points every 1 m from 5 m behind.
    xs = np.arange(-10.0, 41.0, 0.7)
    points = path_points(np.stack([xs, np.full_like(xs, 2.0)], axis=1), CONFIG)
    assert points[:, 0] == pytest.approx(CONFIG.path_offsets())
    assert points[:, 1] == pytest.approx(2.0)


def test_path_points_are_held_at_the_ends():
    path = np.array([[-2.0, 0.0], [0.0, 0.0], [3.0, 0.0], [3.0, 4.0]])
    points = path_points(path, CONFIG)
    assert points[0] == pytest.approx([-2.0, 0.0])      # 5 m behind: only 2 m exist
    assert points[5] == pytest.approx([0.0, 0.0])       # the robot's projection
    assert points[8] == pytest.approx([3.0, 0.0])       # along the bend
    assert points[10] == pytest.approx([3.0, 2.0])
    assert points[-1] == pytest.approx([3.0, 4.0])      # beyond the far end


def test_no_path_or_one_point():
    assert (path_points(np.zeros((0, 2)), CONFIG) == 0).all()
    assert (path_points(np.array([[4.0, 1.0]]), CONFIG) == [4.0, 1.0]).all()


def recording(n=40, seed=0):
    rng = np.random.default_rng(seed)
    obs = rng.normal(size=(n, observation_length(3))).astype(np.float32)
    paths = np.full((n, 64, 2), np.nan, dtype=np.float32)
    lengths = rng.integers(0, 64, size=n)
    for k in range(n):
        paths[k, :lengths[k]] = np.cumsum(rng.uniform(0.5, 1.5, (lengths[k], 2)), 0) - 5
    return obs, paths, lengths


def test_the_vector_is_self_now_then_frames_then_path():
    obs, paths, lengths = recording()
    vectors, grids = episode_features(obs, paths, lengths, CONFIG)
    k = 30
    v = vectors[k]
    assert v[:4] == pytest.approx(obs[k, :4])               # self: the present only
    frames = v[4:4 + 85].reshape(5, 17)
    for i, row in enumerate([30, 25, 20, 15, 10]):
        assert frames[i] == pytest.approx(obs[row, 4:21])
    assert v[89:].reshape(31, 2) == pytest.approx(
        path_points(paths[k, :lengths[k]], CONFIG).astype(np.float32))
    assert grids[k] == pytest.approx(grid(obs[k]))


def test_the_node_and_a_recording_give_the_same_input():
    obs, paths, lengths = recording()
    vectors, grids = episode_features(obs, paths, lengths, CONFIG)
    for k in (0, 3, 20, 39):
        history = obs[max(0, k + 1 - CONFIG.history()):k + 1]   # what the node keeps
        vector, g = features(history, paths[k, :lengths[k]], CONFIG)
        assert vector == pytest.approx(vectors[k])
        assert g == pytest.approx(grids[k])


def test_only_the_rows_asked_for():
    obs, paths, lengths = recording()
    every, _ = episode_features(obs, paths, lengths, CONFIG)
    some, grids = episode_features(obs, paths, lengths, CONFIG, [5, 30])
    assert some == pytest.approx(every[[5, 30]])
    assert episode_features(obs, paths, lengths, CONFIG, [])[0].shape == (0, 151)


def test_another_layout_is_refused():
    with pytest.raises(ValueError, match='not version 2'):
        grid(np.zeros(533 + 3, dtype=np.float32))


def test_member_orders_are_the_vectors_of_the_members_reordered():
    obs, paths, lengths = recording()
    vectors, _ = episode_features(obs, paths, lengths, CONFIG)
    orders = member_orders(CONFIG)
    assert orders.shape == (6, vector_size(CONFIG))
    assert (orders[0] == np.arange(vector_size(CONFIG))).all()
    for columns, order in zip(orders, [(0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0),
                                       (2, 0, 1), (2, 1, 0)]):
        slots = obs[:, 6:21].reshape(len(obs), 3, 5)       # the members, after self, leader
        moved = obs.copy()
        moved[:, 6:21] = slots[:, list(order)].reshape(len(obs), 15)
        reordered, _ = episode_features(moved, paths, lengths, CONFIG)
        assert reordered == pytest.approx(vectors[:, columns])
