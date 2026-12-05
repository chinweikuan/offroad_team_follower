# 0011. Teacher and baseline: one rule program with different inputs

Status: Accepted
Date: 2026-12-05

## Context

Policy 1 learns by imitation. Behavior cloning records a teacher driving and trains the
policy to output the teacher's commands from the student's observations. Alone, it
compounds errors: the student drifts into states the teacher never visited and has no
examples of how to recover. DAgger (Ross et al., 2011) fixes this by letting the student
drive, asking the teacher what it would do in each state the student reaches, adding
those labels to the data and training again, for a few rounds.

So the teacher must drive well and must answer in any state, including the odd ones a
student produces. It may use privileged information: every team member, seen or not, the
members' intent (where their scripts send them) and the perfect terrain map
(requirements, section 3).

The baseline is the classical system the learned methods must beat, with the same
sensing as the student. The behavior rules and their priority are already written down
(requirements, section 4).

## Options

### A. Rules and Nav2

A state machine implements the rules of section 4: it picks a goal point and a speed
limit, and Nav2 plans a path and drives it, which gives velocity commands (ADR 0008).
Simple, and every behavior can be explained. The teacher is only as good as the rules.

### B. A teacher trained with RL

Train a privileged policy with RL in the 2D simulator, as in teacher-student training
for legged robots (Lee et al., 2020; Miki et al., 2022). It could beat hand-written rules,
but it is another round of RL training plus the gap between the 2D simulator and Gazebo
before imitation can even start. It does not fit before the deadline.

### C. Optimization

Plan trajectories with model predictive control, using the members' true future paths.
Smooth, high quality trajectories, but much more to build, and the rule priorities are
hard to write as one cost function.

## Decision

A. The teacher and the baseline run the same rule program and differ only in its
inputs:

| | Team members | Intent | Terrain |
|---|---|---|---|
| Teacher | True positions of all | From the scripts | Perfect map from the DEM |
| Baseline | The detector (ADR 0009) | Constant-velocity prediction | Its own terrain map |
| Student | Learns from the teacher, sees what the baseline sees | Inferred from history | Its own terrain map (ADR 0010) |

The results then read cleanly. The gap between teacher and baseline is what missing
information costs. Where the student lands between them shows how much of that
information learning recovers from partial observations. Only residual RL can go beyond
the teacher, since it is not bound by the rules.

## Consequences

- DAgger runs the teacher in shadow mode: while the student drives, the teacher runs
  alongside on the same true state and computes its command without sending it. Nav2
  keeps internal state (the current path, the controller's warm start), so the teacher
  runs all the time, not only when queried.
- The student copies the teacher's commands, so the teacher's smoothness bounds the
  student's. Nav2's controller (MPPI, Regulated Pure Pursuit or another) is chosen in
  phase 1 by measuring the smoothness metrics.
- The baseline is not a weak straw man: it has the teacher's rules, and loses only the
  information the student also lacks.
- Writing the rules as a state machine will expose gaps and conflicts in section 4.
  Those are fixed in the requirements, and the teacher and baseline change together.
