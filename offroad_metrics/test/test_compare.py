"""Comparing a method with the baseline: pairing and the stratified bootstrap."""

import numpy as np
import pytest

from offroad_metrics.compare import (HIGHER, LOWER, THRESHOLDS, Threshold, acceptance,
                                     compare, compare_tables, judge, pair,
                                     strata_resamples)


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


# Judging against the margins (ADR 0021).

def test_a_fraction_may_be_lower_by_its_margin_but_no_more():
    t = Threshold(HIGHER, 0.05)
    assert judge(t, 0.83, -0.05, 0.02)['worse'] is False
    assert judge(t, 0.83, -0.0501, 0.02)['worse'] is True
    # Clearly better: the whole interval at least the margin above.
    assert judge(t, 0.83, 0.05, 0.09)['clearly_better'] is True
    assert judge(t, 0.83, 0.0499, 0.09)['clearly_better'] is False


def test_events_may_be_more_by_their_margin_but_no_more():
    t = Threshold(LOWER, 0.1)
    assert judge(t, 0.06, -0.03, 0.1)['worse'] is False
    assert judge(t, 0.06, -0.03, 0.1001)['worse'] is True
    assert judge(t, 0.06, -0.3, -0.1)['clearly_better'] is True
    assert judge(t, 0.06, -0.3, -0.0999)['clearly_better'] is False


def test_a_margin_of_the_baseline_is_in_the_metric_s_units():
    t = Threshold(LOWER, 0.10, of_baseline=True)
    row = judge(t, 4.0, -0.1, 0.4)
    assert row['margin'] == pytest.approx(0.4)
    assert row['worse'] is False
    assert judge(t, 4.0, -0.1, 0.41)['worse'] is True


def test_an_interval_across_zero_is_neither_worse_nor_clearly_better():
    row = judge(Threshold(HIGHER, 0.05), 0.8, -0.03, 0.03)
    assert (row['worse'], row['clearly_better']) == (False, False)


def test_the_judgment_at_half_and_one_and_a_half_margins():
    # 0.04 worse at the low end: within 0.05 and 0.075, beyond 0.025.
    row = judge(Threshold(HIGHER, 0.05), 0.8, -0.04, 0.0)
    assert (row['worse_x0.5'], row['worse'], row['worse_x1.5']) == (True, False, False)
    # 0.06 better at the low end: beyond 0.025 and 0.05, not 0.075.
    row = judge(Threshold(HIGHER, 0.05), 0.8, 0.06, 0.1)
    assert (row['better_x0.5'], row['clearly_better'], row['better_x1.5']) == (
        True, True, False)


def test_a_metric_without_a_threshold_is_not_judged():
    row = judge(None, 1.0, -5.0, 5.0)
    assert set(row.values()) == {None}


def test_every_relative_metric_of_the_requirements_has_a_threshold():
    assert set(THRESHOLDS) == {
        'in_range_fraction', 'someone_behind_fraction', 'correct_stop_rate',
        'terrain_interventions', 'people_interventions', 'blocking_events',
        'stuck_events', 'rms_jerk', 'reversals_per_min'}


def test_the_acceptance_names_what_is_worse_and_what_is_clearly_better():
    # The method is 0.1 lower in range in every pair, and has less jerk by half.
    keys = dict(in_range_fraction=[0.8] * 20, rms_jerk=[1.0] * 20)
    method = dict(in_range_fraction=[0.7] * 20, rms_jerk=[0.5] * 20)
    rows = compare_tables(table([0.0] * 20, **keys), table([0.0] * 20, **method),
                          resamples=200)
    text = acceptance(rows).splitlines()[0]
    assert text == ('margins: worse than the baseline: in_range_fraction; '
                    'clearly better: rms_jerk')
