"""Task metrics (requirements, section 5.2; ADR 0017).

- Same-direction travel: the leader's state is walking, as the team script records it
  (ADR 0013). Stopped, waiting for the last member and backtracking are not.
- Distances to the leader are along the trail: the leader's s minus the robot's.
- "Behind the robot" orders everyone by s, resting people and the leader included.
  Someone behind is asked of the robot so that someone sees it and its load (rule 4.2),
  but a scripted overtake can leave nobody behind, and the robot does not pass people
  walking to put them behind it again (ADR 0018). Time with nobody behind counts against
  it except from the moment the last people behind it passed it while overtaking (state
  OVERTAKING, set by the scenario) until someone is behind it again: then it is excused.
  Being passed by someone walking, catching up on a robot too slow, still counts.
  someone_behind_any keeps the unexcused fraction, and excused_s says how much was left
  out (ADR 0017, note of 2026-12-11).
- A leader's stop is a stretch in which the leader is stopped or waiting; one that began
  before the end of the warm-up is not evaluated. The robot has to have stopped within
  STOP_RANGE of the leader by the deadline: STOP_TIME after the stop, plus the time to
  close any distance over STOP_RANGE at MAX_SPEED (rule 4.2: close to 20 m, then stop).
  A stop that ends before the deadline, or whose episode does, is not evaluated.
"""

from dataclasses import dataclass

import numpy as np
from offroad_team.team import State

from offroad_metrics.episode import Episode

RANGE = (10.0, 20.0)   # m to the leader during same-direction travel (rule 4.2)
STOP_RANGE = 20.0      # m: the robot stops within this of a stopped leader
STOP_TIME = 5.0        # s after the leader stops
MAX_SPEED = 1.0        # m/s, the robot's top speed (offroad_description, sim_drive.xacro)
STOPPED_SPEED = 0.05   # m/s: slower than this, the robot has stopped
STOP_STATES = (State.STOPPED, State.WAITING)


def same_direction(ep: Episode) -> np.ndarray:
    return ep.leader_state == State.WALKING


def leader_distance(ep: Episode) -> np.ndarray:
    """m along the trail from the robot to the leader; negative with the robot ahead."""
    return ep.leader_s - ep.robot_s


def _fraction(weight: np.ndarray, mask: np.ndarray, within: np.ndarray) -> float:
    total = weight[mask].sum()
    return float(weight[mask & within].sum() / total) if total > 0 else float('nan')


def same_direction_time(ep: Episode) -> float:
    """s of same-direction travel."""
    return float(ep.weight[same_direction(ep)].sum())


def in_range_fraction(ep: Episode) -> float:
    """Fraction of same-direction travel spent RANGE from the leader; NaN without any."""
    d = leader_distance(ep)
    return _fraction(ep.weight, same_direction(ep), (d >= RANGE[0]) & (d <= RANGE[1]))


def _behind(ep: Episode) -> np.ndarray:
    """(rows, people): that person is behind the robot along the trail."""
    return ep.people_s < ep.robot_s[:, None]


def excused(ep: Episode) -> np.ndarray:
    """(rows,): nobody is behind the robot, since a scripted overtake left nobody."""
    behind = _behind(ep)
    anyone = behind.any(axis=1)
    overtaking = ep.people_state == State.OVERTAKING
    out = np.zeros(len(ep.time), dtype=bool)
    for k in range(1, len(ep.time)):
        if anyone[k]:
            continue
        if anyone[k - 1]:
            passed = behind[k - 1] & ~behind[k]
            out[k] = bool((passed & (overtaking[k - 1] | overtaking[k])).any())
        else:
            out[k] = out[k - 1]
    return out


def someone_behind_fraction(ep: Episode) -> float:
    """Fraction of the time not excused with at least one person behind the robot."""
    return _fraction(ep.weight, ~excused(ep), _behind(ep).any(axis=1))


def someone_behind_any(ep: Episode) -> float:
    """Fraction of all the time with at least one person behind the robot."""
    return _fraction(ep.weight, np.ones(len(ep.time), dtype=bool), _behind(ep).any(axis=1))


@dataclass(frozen=True)
class Stop:
    start: float        # s, when the leader stopped
    distance: float     # m from the robot to the leader then, along the trail
    deadline: float     # s
    evaluated: bool     # the leader was still stopped at the deadline
    correct: bool       # the robot had stopped within STOP_RANGE by then


def leader_stops(ep: Episode) -> list[Stop]:
    stopped = np.isin(ep.leader_state, STOP_STATES)
    stops = []
    k, n = 0, len(stopped)
    while k < n:
        if not stopped[k]:
            k += 1
            continue
        j = k
        while j + 1 < n and stopped[j + 1]:
            j += 1
        if k > 0:  # a stop at the first row began before the end of the warm-up
            start = float(ep.time[k])
            distance = float(leader_distance(ep)[k])
            deadline = start + STOP_TIME + max(distance - STOP_RANGE, 0.0) / MAX_SPEED
            evaluated = bool(ep.time[j] >= deadline)
            correct = False
            if evaluated:
                at = int(np.searchsorted(ep.time, deadline))
                correct = bool(abs(ep.robot_speed[at]) < STOPPED_SPEED
                               and leader_distance(ep)[at] <= STOP_RANGE)
            stops.append(Stop(start, distance, deadline, evaluated, correct))
        k = j + 1
    return stops


def task_metrics(ep: Episode) -> dict:
    every = leader_stops(ep)
    stops = [s for s in every if s.evaluated]
    correct = sum(s.correct for s in stops)
    return {
        'same_direction_s': round(same_direction_time(ep), 2),
        'in_range_fraction': in_range_fraction(ep),
        'someone_behind_fraction': someone_behind_fraction(ep),
        'someone_behind_any': someone_behind_any(ep),
        'someone_behind_excused_s': round(float(ep.weight[excused(ep)].sum()), 2),
        # A robot far behind gets more time, so fewer of its stops may be evaluated.
        'stops_total': len(every),
        'stops_evaluated': len(stops),
        'stops_correct': correct,
        'correct_stop_rate': correct / len(stops) if stops else float('nan'),
    }
