"""Absolute thresholds, checked in every run of every scenario."""

import math

import pytest

from offroad_metrics.absolute import acceptance, check, without_people_interventions


def run(scenario='S1', seed=100000, gap='2.0', close='0', passes='0', tipped='False',
        people='0', status='ok'):
    return {'scenario': scenario, 'seed': str(seed), 'status': status,
            'min_robot_caused_gap': gap, 'robot_caused_close_s': close,
            'passes_between': passes, 'tipped': tipped, 'people_interventions': people}


def find(checked, metric, scenario='S1'):
    return next(r for r in checked if r['scenario'] == scenario and r['metric'] == metric)


def test_runs_that_meet_every_threshold():
    checked = check([run(seed=n) for n in range(100000, 100010)])
    assert all(r['failed'] == 0 and r['runs'] == 10 for r in checked)
    assert acceptance(checked) == 'absolute thresholds: met in every run of every scenario'


def test_the_thresholds_at_their_edges():
    checked = check([run(seed=1, gap='0.5', close='5')])
    assert find(checked, 'min_robot_caused_gap')['failed'] == 0
    assert find(checked, 'robot_caused_close_s')['failed'] == 0
    checked = check([run(seed=1, gap='0.499', close='5.1')])
    assert find(checked, 'min_robot_caused_gap')['failed'] == 1
    assert find(checked, 'robot_caused_close_s')['failed'] == 1


def test_one_pass_between_or_one_tip_over_fails():
    checked = check([run(seed=1, passes='1'), run(seed=2, tipped='True')])
    assert find(checked, 'passes_between')['seeds'] == [1]
    assert find(checked, 'tipped')['seeds'] == [2]


def test_a_robot_that_approached_no_one_meets_the_minimum_distance():
    checked = check([run(seed=1, gap=''), run(seed=2, gap='1.7')])
    row = find(checked, 'min_robot_caused_gap')
    assert row['failed'] == 0
    assert row['worst'] == pytest.approx(1.7)


def test_one_run_failing_fails_its_scenario_however_good_the_others():
    # Nine runs far away do not make up for one close call.
    rows = [run(seed=n, gap='2.5') for n in range(9)] + [run(seed=9, gap='0.3')]
    rows += [run(scenario='S2', seed=n) for n in range(10)]
    checked = check(rows)
    row = find(checked, 'min_robot_caused_gap')
    assert (row['failed'], row['seeds'], row['worst']) == (1, [9], pytest.approx(0.3))
    assert find(checked, 'min_robot_caused_gap', 'S2')['failed'] == 0
    assert acceptance(checked) == ('absolute thresholds not met: S1 min_robot_caused_gap '
                                   'in 1 of 10 runs (seeds 9)')


def test_an_episode_not_saved_is_an_error():
    with pytest.raises(ValueError, match='S1 seed 3 is not_saved'):
        check([run(seed=3, status='not_saved')])


def test_close_time_over_the_runs_without_people_interventions():
    rows = [run(seed=1, close='4', people='1'), run(seed=2, close='2'),
            run(seed=3, close='1'), run(scenario='S2', seed=1, people='2')]
    s1, s2 = without_people_interventions(rows)
    assert (s1['runs'], s1['longest_close_s']) == (2, 2.0)
    assert s2['runs'] == 0 and math.isnan(s2['longest_close_s'])
