import pytest

from offroad_lockstep.schedule import (
    NAMES, STAGES, due, parse_participants, plan, step_index)


def test_step_index():
    assert step_index(0.0) == 0
    assert step_index(12.35) == 247
    assert step_index(12.349999) == 247


def test_grid_stages_on_even_steps_and_people_moves_on_odd():
    by_name = {s.name: s for s in STAGES}
    assert due(by_name['decide'], 10) and not due(by_name['decide'], 11)
    assert due(by_name['move_people'], 11) and not due(by_name['move_people'], 10)
    assert due(by_name['control'], 10) and due(by_name['control'], 11)


def test_plan_keeps_the_stage_order_and_skips_stages_without_nodes():
    participants = parse_participants([
        'monitor=/episode_monitor', 'control=/sim_time_controller',
        'decide=/follower', 'decide=/teacher/follower', 'filter=/safety_filter'])
    assert participants['decide'] == ['/follower', '/teacher/follower']
    assert [[s.name for s in g] for g in plan(4, participants)] == [
        ['decide'], ['control'], ['filter'], ['monitor']]
    assert [[s.name for s in g] for g in plan(5, participants)] == [['control'], ['filter']]


def test_stages_of_a_group_run_together():
    participants = parse_participants(
        [f'{name}=/n' for name in NAMES])
    assert [[s.name for s in g] for g in plan(4, participants)] == [
        ['perception', 'people'], ['detect', 'teacher_map', 'obs_costmap'], ['observe'],
        ['decide'], ['control'], ['filter'], ['record', 'monitor']]
    assert [[s.name for s in g] for g in plan(5, participants)] == [
        ['control', 'move_people'], ['filter']]


def test_every_step_runs_the_decision_before_the_command_it_feeds():
    group = {s.name: s.group for s in STAGES}
    assert group['perception'] < group['obs_costmap'] < group['observe']
    assert group['people'] < group['detect'] < group['observe'] < group['decide']
    assert group['decide'] < group['control'] < group['filter'] < group['record']


@pytest.mark.parametrize('entry', ['decide', 'nowhere=/x', 'decide='])
def test_bad_participants(entry):
    with pytest.raises(ValueError):
        parse_participants([entry])
