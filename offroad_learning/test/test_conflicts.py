"""Measuring conflicts: alike observations, commands far apart."""

import numpy as np
import pytest

from offroad_learning.conflicts import consecutive, measure
from offroad_learning.dataset import Data


def data(angular_a, angular_b, episodes=4, rows=200, seed=0):
    """Pairs of episodes that see the same, slowly changing inputs; in the first of each
    pair the label's angular part is angular_a, in the second angular_b."""
    rng = np.random.default_rng(seed)
    vectors, grids, labels, episode, row = [], [], [], [], []
    for e in range(episodes):
        if e % 2 == 0:
            walk = np.cumsum(rng.normal(scale=0.05, size=(rows, 151)), axis=0)
            g = rng.random((rows, 2, 16, 16))
        vectors.append(walk)
        grids.append(g)
        angular = angular_a if e % 2 == 0 else angular_b
        labels.append(np.tile([0.2, angular], (rows, 1)))
        episode.append(np.full(rows, e))
        row.append(np.arange(rows))
    return Data(np.concatenate(grids).astype(np.float16),
                np.concatenate(vectors).astype(np.float32),
                np.concatenate(labels).astype(np.float32),
                np.concatenate(episode).astype(np.int32),
                np.concatenate(row).astype(np.int32),
                [{'scenario': f'S{1 + e // 2}', 'seed': e} for e in range(episodes)])


def test_the_same_inputs_with_opposite_turns_all_conflict():
    result = measure(data(0.6, -0.6), queries=200)
    assert result['close_pairs'] == 200
    assert result['conflicts'] == pytest.approx((0.0, 1.0, 1.0))
    assert result['reference'] == pytest.approx((0.0, 0.0, 0.0))
    assert set(result['by_scenario']) == {'S1', 'S2'}


def test_the_same_inputs_with_the_same_turn_do_not():
    result = measure(data(0.6, 0.6), queries=200)
    assert result['conflicts'] == pytest.approx((0.0, 0.0, 0.0))


def test_consecutive_rows_stay_within_an_episode():
    a, b = consecutive(data(0.0, 0.0, episodes=2, rows=5))
    assert list(a) == [0, 1, 2, 3, 5, 6, 7, 8] and list(b) == [1, 2, 3, 4, 6, 7, 8, 9]
