"""The leader's mode: from the script, and judged with hysteresis."""

from offroad_team.team import State

from offroad_follower.leader_mode import Mode, ModeJudge, mode_of_state

DT = 0.1


def judge(speeds, progresses=None):
    j = ModeJudge()
    progresses = speeds if progresses is None else progresses
    return [j.update(k * DT, v, p) for k, (v, p) in enumerate(zip(speeds, progresses))]


def test_from_the_script():
    assert mode_of_state(State.WALKING) == Mode.FOLLOW
    assert mode_of_state(State.STOPPED) == Mode.STOP
    assert mode_of_state(State.WAITING) == Mode.STOP
    assert mode_of_state(State.BACKTRACKING) == Mode.WAIT


def test_starts_stopped_and_follows_at_once():
    modes = judge([0.0] * 10 + [0.5] * 5)
    assert modes[0] == Mode.STOP and modes[-1] == Mode.FOLLOW and modes[10] == Mode.FOLLOW


def test_stopped_after_a_second_below_the_threshold():
    modes = judge([0.5] * 5 + [0.05] * 15)
    assert modes[5 + 9] == Mode.FOLLOW  # 0.9 s
    assert modes[5 + 10] == Mode.STOP  # 1.0 s


def test_does_not_flicker_between_the_thresholds():
    # Slowing to 0.15 m/s, between stopped (0.1) and walking (0.2): still following.
    modes = judge([0.5] * 5 + [0.15, 0.18, 0.12, 0.15] * 10)
    assert set(modes[5:]) == {Mode.FOLLOW}
    # A brief dip under 0.1 m/s does not stop it either.
    modes = judge([0.5] * 5 + [0.05] * 5 + [0.15] * 20)
    assert set(modes[5:]) == {Mode.FOLLOW}


def test_walking_back_after_a_second():
    modes = judge([0.5] * 5 + [0.5] * 15, [0.5] * 5 + [-0.5] * 15)
    assert modes[5 + 9] != Mode.WAIT
    assert modes[5 + 10] == Mode.WAIT
    # Stopping after walking back: stopped a second later.
    j = ModeJudge()
    for k in range(20):
        j.update(k * DT, 0.5, -0.5)
    assert j.mode == Mode.WAIT
    assert [j.update(2.0 + k * DT, 0.0, 0.0) for k in range(11)][-1] == Mode.STOP
