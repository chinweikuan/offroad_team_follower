"""The leader's mode, the first layer of the rule program (ADR 0018).

| Mode | The leader | Rule 4.2 |
|---|---|---|
| FOLLOW | walks on | Stay 10 to 20 m behind |
| STOP | has stopped, or waits for the last member | Stop; from farther than 20 m, close to 20 m first |
| WAIT | walks back toward the robot | Wait in place, at least 1.5 m from them |

The teacher reads the mode from the script's state. The baseline judges it from the
leader's velocity, with hysteresis so that it does not flicker: stopped after
STOPPED_TIME s below STOPPED_SPEED, walking again above WALKING_SPEED along the path,
walking back after BACK_TIME s going back along the path faster than BACK_SPEED. Going
back is measured by the leader's own progress along the path, not by the distance to
the robot, which also shrinks when the robot drives on. Between the thresholds the mode
stays as it was. It starts as STOP: the leader stands still in the warm-up.
"""

from enum import IntEnum

from offroad_team.team import State

STOPPED_SPEED = 0.1  # m/s
STOPPED_TIME = 1.0  # s
WALKING_SPEED = 0.2  # m/s along the path
BACK_SPEED = 0.1  # m/s back along the path
BACK_TIME = 1.0  # s


class Mode(IntEnum):
    FOLLOW = 1
    STOP = 2
    WAIT = 3


def mode_of_state(state: State) -> Mode:
    if state == State.WALKING:
        return Mode.FOLLOW
    if state == State.BACKTRACKING:
        return Mode.WAIT
    return Mode.STOP  # stopped or waiting for the last member


class ModeJudge:
    def __init__(self):
        self.mode = Mode.STOP
        self._slow_since = None
        self._back_since = None

    def update(self, time: float, speed: float, progress: float) -> Mode:
        """speed: the leader's speed; progress: its component along the path (m/s)."""
        self._slow_since = (self._slow_since if self._slow_since is not None else time) \
            if speed < STOPPED_SPEED else None
        self._back_since = (self._back_since if self._back_since is not None else time) \
            if progress < -BACK_SPEED else None
        if progress > WALKING_SPEED:
            self.mode = Mode.FOLLOW
        elif self._back_since is not None and time - self._back_since >= BACK_TIME - 1e-9:
            self.mode = Mode.WAIT
        elif self._slow_since is not None and time - self._slow_since >= STOPPED_TIME - 1e-9:
            self.mode = Mode.STOP
        return self.mode
