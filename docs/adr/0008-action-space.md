# 0008. Velocity commands through a shared safety filter

Status: Partly superseded by 0023 (Policy 1's output)
Date: 2026-12-05

## Context

Four methods are compared (requirements, section 6): a classical baseline, a privileged
teacher, Policy 1 (behavior cloning with DAgger) and residual RL on top of Policy 1. They
must share one action format so that they can be swapped on the same robot and measured
the same way.

A follower's control splits into layers:

1. Decision: where the robot should be, for example a point behind the leader.
2. Path planning: a path to that point around costly terrain (Nav2 and the costmap,
   ADR 0007).
3. Motion control: velocity commands (`cmd_vel`) along the path.
4. Actuation: wheel or leg control, handled by the robot.

A learned policy can take over from layer 1 or from layer 3.

What the project studies is how the robot moves with the team: it must not block a team
member, must yield, must stop when the leader stops, and must move in ways that are easy
to read. Several metrics depend on speed and its changes over time: blocking episodes,
time closer than 1.5 m, RMS jerk and steering reversals (requirements, section 5.2).

## Options

### A. Goal points (the policy replaces layer 1)

The policy outputs a point near the robot; Nav2 plans and drives to it. Terrain is
handled by Nav2, and the policy cannot drive into a lethal cell. But speed, stopping and
yielding are decided by Nav2's controller, not by the policy, so the methods would
differ mostly in where they place points. A rule-based teacher already places points
well, which leaves learning little to add. Smoothness would measure Nav2, not the
methods.

### B. Velocity commands, unfiltered (the policy replaces layers 1 to 3)

The policy outputs linear and angular velocity. It controls everything the social and
smoothness metrics measure. But nothing stops it from driving off a ledge while it is
learning or when it meets a situation it was not trained on, and a tip-over fails the
absolute threshold.

### C. Velocity commands through a safety filter

As B, but every method's command passes through the same filter, which slows or stops
the robot when the command would take it into a lethal cell of the costmap. The filter
does not plan; it only vetoes.

## Decision

C. The policy outputs linear and angular velocity, because the behavior the project
studies is in speed and timing, not only in where to go. The filter keeps terrain
failures out of the comparison without deciding for the policy.

## Consequences

- Every method, including the baseline and the teacher, publishes velocity commands that
  pass through the same filter. The baseline and the teacher get them from Nav2's
  controller (ADR 0011).
- The number of filter interventions per run becomes a metric: a method that leans on
  the filter is not driving safely on its own. To be added to the requirements with the
  other metrics.
- The policy no longer gets terrain avoidance from Nav2, so it must see the terrain
  itself (ADR 0010).
- The filter's design (how far it looks ahead, slowing or stopping) is decided with the
  baseline in phase 1, since it is tuned together with Nav2's controller.
- Residual RL adds a correction to Policy 1's velocity, in the same format.
- A 2D simulator for fast RL training must produce the same observations and accept the
  same velocity commands. Its gap to Gazebo is measured, not assumed away.
