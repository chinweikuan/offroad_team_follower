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


# The past frames in the present robot frame (ADR 0028).
EGO = FeatureConfig(ego_frames=True)


def seen_from(pose, xy):
    """(x, y) in odom as seen from a robot at pose (x, y, yaw)."""
    dx, dy = xy[0] - pose[0], xy[1] - pose[1]
    c, s = np.cos(pose[2]), np.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy


def driving(n=40, seed=1):
    """A recording whose robot drives and turns, a standing leader and member 0, member 1
    walking, member 2 never detected; and the robot's poses."""
    obs, paths, lengths = recording(n, seed)
    t = np.arange(n) * 0.1
    poses = np.stack([3.0 + 0.6 * t, -1.0 + 0.2 * t ** 2, 0.3 + 0.4 * t], axis=1)
    leader, member = (12.0, 4.0), (7.0, 2.5)
    for k in range(n):
        obs[k, 4:6] = seen_from(poses[k], leader)
        obs[k, 6:9] = (1.0, 0.0, 1.0)
        obs[k, 9:11] = seen_from(poses[k], member)
        obs[k, 11:14] = (1.0, 1.0, 0.0)
        obs[k, 14:16] = seen_from(poses[k], (5.0 + 1.2 * t[k], 0.0))
        obs[k, 16:21] = 0.0
    return obs, paths, lengths, poses


def test_ego_frames_are_off_by_default_and_round_trip():
    assert not CONFIG.ego_frames
    assert FeatureConfig.from_dict({k: v for k, v in CONFIG.to_dict().items()
                                    if k != 'ego_frames'}) == CONFIG   # older models
    assert FeatureConfig.from_dict(EGO.to_dict()) == EGO
    assert vector_size(EGO) == vector_size(CONFIG)


def test_off_the_poses_change_nothing():
    obs, paths, lengths, poses = driving()
    plain, _ = episode_features(obs, paths, lengths, CONFIG)
    given, _ = episode_features(obs, paths, lengths, CONFIG, poses=poses)
    assert (plain == given).all()


def test_people_standing_still_have_equal_frames_from_a_moving_robot():
    obs, paths, lengths, poses = driving()
    k = 30
    seen = episode_features(obs, paths, lengths, CONFIG)[0][k, 4:89].reshape(5, 17)
    moved = episode_features(obs, paths, lengths, EGO, poses=poses)[0][k, 4:89]
    moved = moved.reshape(5, 17)
    assert np.ptp(seen[:, 0]) > 1.0                       # as seen, the leader moves
    for at in (0, 1, 5, 6):                               # leader x, y; member 0 x, y
        assert moved[:, at] == pytest.approx(moved[0, at], abs=1e-4)
    assert moved[0] == pytest.approx(seen[0])             # the present is as seen


def test_a_walking_member_shows_its_own_motion():
    obs, paths, lengths, poses = driving()
    moved = episode_features(obs, paths, lengths, EGO, poses=poses)[0][30, 4:89]
    moved = moved.reshape(5, 17)
    walked = [np.hypot(*(moved[0, 10:12] - moved[i, 10:12])) for i in range(5)]
    assert walked == pytest.approx([0.0, 0.6, 1.2, 1.8, 2.4], abs=1e-4)   # 1.2 m/s


def test_undetected_members_and_the_flags_are_kept():
    obs, paths, lengths, poses = driving()
    seen = episode_features(obs, paths, lengths, CONFIG)[0][:, 4:89].reshape(-1, 5, 17)
    moved = episode_features(obs, paths, lengths, EGO, poses=poses)[0]
    moved = moved[:, 4:89].reshape(-1, 5, 17)
    flags = [2, 3, 4, 7, 8, 9, 12, 13, 14, 15, 16]        # each slot's flags; slot 2 all
    assert (moved[:, :, flags] == seen[:, :, flags]).all()
    assert (moved[:, :, 15:17] == 0).all()


def test_with_ego_frames_the_node_and_a_recording_give_the_same_input():
    obs, paths, lengths, poses = driving()
    vectors, _ = episode_features(obs, paths, lengths, EGO, poses=poses)
    for k in (0, 3, 20, 39):
        start = max(0, k + 1 - EGO.history())             # what the node keeps
        vector, _ = features(obs[start:k + 1], paths[k, :lengths[k]], EGO,
                             poses[start:k + 1])
        assert vector == pytest.approx(vectors[k])


def test_ego_frames_need_every_pose():
    obs, paths, lengths, poses = driving()
    with pytest.raises(ValueError, match='poses'):
        episode_features(obs, paths, lengths, EGO)
    poses[20] = np.nan
    with pytest.raises(ValueError, match='pose'):
        episode_features(obs, paths, lengths, EGO, [25], poses)
