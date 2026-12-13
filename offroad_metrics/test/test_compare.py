"""Comparing a method with the baseline: pairing and the stratified bootstrap."""

import numpy as np
import pytest

from offroad_metrics.compare import compare, compare_tables, pair, strata_resamples


def table(values, scenarios=('S1', 'S2'), seeds=range(100000, 100010), **columns):
    """Rows of a compute_metrics table: `values` is the metric `m` per row, in scenario
    then seed order; other columns are lists in the same order."""
    keys = [(s, n) for s in scenarios for n in seeds]
    rows = []
    for i, (s, n) in enumerate(keys):
        row = {'scenario': s, 'seed': str(n), 'method': 'x', 'status': 'ok',
               'm': '' if values[i] is None else str(values[i])}
        row.update({c: str(v[i]) for c, v in columns.items()})
        rows.append(row)
    return rows


def first(rows, scenario='all', metric='m'):
    return next(r for r in rows if r['scenario'] == scenario and r['metric'] == metric)


def test_the_same_episodes_differ_by_nothing():
    values = list(np.random.default_rng(1).normal(size=20))
    row = first(compare_tables(table(values), table(values), resamples=200))
    assert (row['difference'], row['low'], row['high']) == (0.0, 0.0, 0.0)


def test_a_shift_in_every_pair_is_its_interval_exactly():
    # Paired, a seed's own difficulty drops out: whatever the spread between seeds, a
    # method 0.3 higher in every pair has the interval [0.3, 0.3].
    values = np.random.default_rng(2).normal(scale=5.0, size=20)
    row = first(compare_tables(table(list(values)), table(list(values + 0.3)),
                               resamples=200))
    assert row['difference'] == pytest.approx(0.3)
    assert (row['low'], row['high']) == (pytest.approx(0.3), pytest.approx(0.3))


def test_resampling_keeps_each_scenario_and_its_number_of_pairs():
    scenarios = np.array(['S1'] * 3 + ['S2'] * 7)
    idx = strata_resamples(scenarios, 500, np.random.default_rng(0))
    assert idx.shape == (500, 10)
    assert set(scenarios[idx[:, :3]].ravel()) == {'S1'}
    assert set(scenarios[idx[:, 3:]].ravel()) == {'S2'}
    # With replacement: some samples repeat a pair.
    assert any(len(set(r)) < 10 for r in idx)


def test_a_scenario_with_a_difference_widens_the_interval_but_does_not_move_the_ends():
    # S1 differs by 0 in every pair; S2 by 0 or 1. The pooled difference resamples S2's
    # ten pairs only: its ends stay within what S2 alone allows, halved.
    d = [0.0] * 10 + [0, 1] * 5
    rows = compare_tables(table([0.0] * 20), table(d), resamples=2000)
    pooled, s1, s2 = first(rows), first(rows, 'S1'), first(rows, 'S2')
    assert pooled['difference'] == pytest.approx(0.25)
    assert (s1['low'], s1['high']) == (0.0, 0.0)
    assert 0.0 < pooled['low'] < 0.25 < pooled['high'] < 0.5
    assert pooled['low'] == pytest.approx(s2['low'] / 2, abs=0.05)


def test_episodes_that_do_not_pair_are_an_error():
    baseline = table([0.0] * 20)
    method = table([0.0] * 20)[:-1]
    with pytest.raises(ValueError, match='only in baseline: S2 100009'):
        pair(baseline, method)


def test_an_episode_not_saved_is_an_error():
    method = table([0.0] * 20)
    method[3]['status'] = 'not_saved'
    with pytest.raises(ValueError, match='S1 seed 100003 is not_saved'):
        pair(table([0.0] * 20), method)


def test_an_empty_metric_leaves_its_pair_out():
    values = [1.0] * 20
    method = [2.0] * 19 + [None]
    row = first(compare_tables(table(values), table(method), resamples=200))
    assert row['pairs'] == 19
    assert row['difference'] == pytest.approx(1.0)


def test_a_rate_is_its_totals_not_the_mean_of_rates():
    # The baseline gets 1 of 1 stop right in one episode and 0 of 3 in another: a mean
    # of rates says 0.5, the totals 1 of 4. Episodes without a stop weigh nothing.
    n = 2
    baseline = {'stops_correct': np.array([1.0, 0.0]),
                'stops_evaluated': np.array([1.0, 3.0]),
                'correct_stop_rate': np.array([1.0, 0.0])}
    method = {'stops_correct': np.array([1.0, 2.0]),
              'stops_evaluated': np.array([1.0, 3.0]),
              'correct_stop_rate': np.array([1.0, 2 / 3])}
    rows = compare(baseline, method, np.array(['S1'] * n), resamples=200)
    rate = next(r for r in rows if r['metric'] == 'correct_stop_rate')
    assert rate['baseline'] == pytest.approx(0.25)
    assert rate['method'] == pytest.approx(0.75)
    assert rate['difference'] == pytest.approx(0.5)


def test_booleans_count_as_one_and_zero():
    rows = table([0.0] * 20, tipped=['False'] * 19 + ['True'])
    _, _, method = pair(table([0.0] * 20, tipped=['False'] * 20), rows)
    assert method['tipped'].sum() == 1.0


def test_the_interval_is_the_same_each_time():
    values = list(np.random.default_rng(3).normal(size=20))
    other = list(np.random.default_rng(4).normal(size=20))
    a = first(compare_tables(table(values), table(other), resamples=300))
    b = first(compare_tables(table(values), table(other), resamples=300))
    assert (a['low'], a['high']) == (b['low'], b['high'])
