"""The rule program of the baseline and the teacher (ADR 0011, ADR 0018), without ROS.

Every step it takes a View and returns a Plan, in two layers:

1. The leader's mode (leader_mode.py) gives a target along the path and a speed limit:

   | Mode | Target | Speed |
   |---|---|---|
   | FOLLOW | NEAR_GAP behind the leader, never behind the robot | The leader's progress, plus GAP_GAIN per meter beyond TARGET_GAP: it settles 15 m behind |
   | STOP | The robot's place within FAR_GAP of the leader, else FAR_GAP behind them | 0, or MAX_SPEED to close in |
   | WAIT | The robot's place; backing away to WAIT_GAP behind the leader along the path | 0, or BACK_SPEED |

2. Constraints tighten it, from the lowest priority of section 4.1 to the highest:
   team position (here), then not blocking, passing a resting member, not passing
   between two people and the safety distance (constraints.py).

Team position: members follow the nearest person ahead of them, not the robot
(offroad_team), so one walking behind the robot closes in on it whenever the robot is
farther behind the person ahead than that member's own gap, and steps around it: then
nobody is behind the robot. While following, someone behind who is not resting and
gains on the robot moves the set point from TARGET_GAP toward NEAR_GAP, the nearer
they are: the robot keeps ahead of them without leaving 10 to 20 m of the leader. How
far it moves also grows with how fast they gain, from nothing to all at GAINING: someone
walking at the robot's pace would otherwise switch it on and off every step (phase 2.d,
RMS jerk 0.91 against 0.56 with true positions in the same episode). The
only constraint that speeds the robot up; the ones after it may still slow it down.
A member overtaking faster than the robot can go is not outrun; not blocking makes way.
Someone walking within HELD_BEHIND behind it is held back by it, at its pace, and does
not gain on it: then, between NEAR_GAP and TARGET_GAP of the leader, it keeps the
leader's pace instead of slowing to open the gap. Slowing, it kept a member behind
slower than the one they followed until they passed it (S1, S4, phase 2.d).

Distances to the leader are along the path, as the metrics measure them along the trail.
"""

from dataclasses import dataclass, replace

import numpy as np
from offroad_team.team import State

from offroad_follower.constraints import (STANDOFF, Memory, keep_distance, not_blocking,
                                          not_passing_between, pass_resting, passing_beside)
from offroad_follower.leader_mode import WALKING_SPEED, Mode, ModeJudge, mode_of_state
from offroad_follower.plan import Plan
from offroad_follower.view import View

TARGET_GAP = 15.0  # m along the path, the middle of rule 4.2's 10 to 20 m
NEAR_GAP = 10.0  # m
FAR_GAP = 20.0  # m
MAX_SPEED = 1.0  # m/s, the stand-in's limit (offroad_description)
GAP_GAIN = 0.2  # 1/s: speed added per meter of gap beyond TARGET_GAP
BEHIND_FAR = 8.0  # m along the path, someone behind farther than this does not count
BEHIND_NEAR = 2.0  # m, someone behind this close moves the set point to NEAR_GAP
GAINING = 0.15  # m/s faster along the path than the robot's plan: the full pull
HELD_BEHIND = 3.0  # m along the path: someone walking this close behind is held back by it
WAIT_GAP = STANDOFF  # m along the path, center to center: 1.6 m body to body
BACK_SPEED = 0.8  # m/s, the leader's fastest walking back



@dataclass(frozen=True)
class Situation:
    """A View with what every rule needs measured once."""

    view: View
    mode: Mode
    memory: Memory
    robot_s: float
    robot_d: float
    leader_s: float
    progress: float  # m/s, the leader's speed along the path
    people_s: np.ndarray  # along the path, in the order of view.people
    people_d: np.ndarray  # to the left of the path
    people_along: np.ndarray  # m/s along the path

    @property
    def gap(self) -> float:
        return self.leader_s - self.robot_s


class RuleProgram:
    def __init__(self):
        self.judge = ModeJudge()
        self.memory = Memory()

    def situation(self, view: View) -> Situation:
        path = view.path
        robot_s, robot_d = path.project(view.robot[0], view.robot[1])
        sd = np.array([path.project(p.x, p.y) for p in view.people])
        leader_s = float(sd[0, 0])
        h = float(path.heading(leader_s))
        progress = float(np.dot(view.leader.velocity, [np.cos(h), np.sin(h)]))
        if view.leader.state is not None:
            mode = mode_of_state(view.leader.state)
        else:
            mode = self.judge.update(view.time, float(np.hypot(*view.leader.velocity)),
                                     progress)
        headings = path.heading(sd[:, 0])
        along = np.array([np.dot(p.velocity, [np.cos(h), np.sin(h)])
                          for p, h in zip(view.people, headings)])
        return Situation(view, mode, self.memory, robot_s, robot_d, leader_s, progress,
                         sd[:, 0], sd[:, 1], along)

    def step(self, view: View) -> Plan:
        situation = self.situation(view)
        plan = base_plan(situation)
        for constraint in CONSTRAINTS:
            plan = constraint(situation, plan)
        return plan


def base_plan(situation: Situation) -> Plan:
    here, gap, mode = situation.robot_s, situation.gap, situation.mode
    if mode == Mode.FOLLOW:
        speed = follow_speed(situation, TARGET_GAP)
        target = max(situation.leader_s - NEAR_GAP, here)
        return Plan(mode, target, speed, reasons=(f'follow: {gap:.1f} m behind the leader',))
    if mode == Mode.STOP and gap > FAR_GAP:
        return Plan(mode, situation.leader_s - FAR_GAP, MAX_SPEED,
                    reasons=(f'leader stopped: closing in from {gap:.1f} m',))
    if mode == Mode.WAIT and gap < WAIT_GAP:
        return Plan(mode, situation.leader_s - WAIT_GAP, BACK_SPEED,
                    reasons=(f'leader walking back: backing away from {gap:.1f} m',))
    why = 'leader stopped' if mode == Mode.STOP else 'leader walking back: waiting'
    return Plan(mode, here, 0.0, reasons=(f'{why}, {gap:.1f} m',))


def follow_speed(situation: Situation, set_point: float) -> float:
    gap = situation.gap
    return float(np.clip(situation.progress + GAP_GAIN * (gap - set_point), 0.0, MAX_SPEED))


def keep_someone_behind(situation: Situation, plan: Plan) -> Plan:
    if situation.mode != Mode.FOLLOW:
        return plan
    behind = situation.robot_s - situation.people_s
    gaining = np.clip((situation.people_along - plan.speed) / GAINING, 0.0, 1.0)
    resting = np.array([p.state == State.RESTING for p in situation.view.people])
    walking = (behind > 0.0) & ~resting & (situation.people_along > WALKING_SPEED)
    walking[0] = False  # the leader is not behind
    walking[passing_beside(situation, plan.speed)] = False  # overtaking it: let them by
    near = walking & (behind < BEHIND_FAR) & (gaining > 0.0)
    closeness = np.clip((BEHIND_FAR - behind) / (BEHIND_FAR - BEHIND_NEAR), 0.0, 1.0)
    pull = np.where(near, closeness * gaining, 0.0)
    k = int(np.argmax(pull))
    set_point = TARGET_GAP - (TARGET_GAP - NEAR_GAP) * pull[k]
    speed = follow_speed(situation, set_point) if near.any() else plan.speed
    reason = f'set point {set_point:.1f} m'
    held = walking & (behind < HELD_BEHIND)
    if held.any() and situation.gap > NEAR_GAP:
        pace = float(np.clip(situation.progress, 0.0, MAX_SPEED))
        if pace > speed:
            k = int(np.argmin(np.where(held, behind, np.inf)))
            speed, reason = pace, "keeping the leader's pace"
    if speed <= plan.speed:
        return plan
    who = situation.view.people[k].id
    return replace(plan, speed=speed, reasons=plan.reasons + (
        f'team position: member {who} {behind[k]:.1f} m behind, {reason}',))


# From the lowest priority to the highest (section 4.1).
CONSTRAINTS = (keep_someone_behind, not_blocking, pass_resting, not_passing_between,
               keep_distance)
