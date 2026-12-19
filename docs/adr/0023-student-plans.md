# 0023. The student plans: imitation at the rule program's output

Status: Accepted; its output, standing still and execution superseded by ADR 0025
Date: 2026-12-15

Supersedes ADR 0022, and ADR 0008 for the output of Policy 1, the student (the
requirements' third method).

## Context

Under ADR 0022 the student output velocity commands, as ADR 0008 decided for every
learned policy. The teacher and the baseline do not: their rule program outputs a plan
(how far along the path to go, a speed limit and an offset to its side, ADR 0018), and
the same execution turns it into a command:

| Layer | Teacher and baseline | Student under 0022 |
|---|---|---|
| 1. Sensing | Truth (teacher) or the robot's sensing (baseline) | The baseline's sensing |
| 2. Inference and decision | The rule program, hand-written | The network |
| 3. Execution | `route()`, RPP, acceleration and jerk limits, the safety filter | The safety filter only |

The student therefore replaced layers 2 and 3, and its comparison with the baseline was
not only of inference. Layer 3 shapes exactly the metrics that differ: on 60 validation
episodes (seeds 9000 to 9009, S1 to S6) the teacher and the baseline are not clearly
different in range, someone behind, too close, interventions or stops, and differ in
steering reversals (0.17 against 4.0 a minute), RMS jerk (0.49 against 0.65) and time
blocking (1.0 against 2.2 s). They share layer 3, so these differences come from the
decisions alone. The jerk limit in layer 3 alone took RMS jerk from 0.53 to 0.40 (ADR
0018, note of 2026-12-11).

ADR 0008 rejected goal points because the controller would then decide speed, stopping
and yielding. A plan does not leave them to it: its speed limit decides speed and
stopping, its offset yielding. What the controller keeps is tracking the route.

The six rounds under ADR 0022 (its notes) still teach what this record builds on:

- training seeds and the simulation are noisy (in range 0.73 to 0.81 over three seeds on
  the same data), and 30 episodes could not tell rounds apart; round 5, chosen on them,
  drove worse on the next 30 seeds (in range 0.79 against 0.85);
- the student's error was not per-step noise: 61 to 81% of its power against the shadow
  teacher was at periods over 5 s, under 5% under 1 s. It made different decisions for
  seconds, so it is a decision-layer problem;
- adding everyone's true position and script state to the input lowered the held-out
  loss only from 0.168 to 0.154–0.161; the remaining error is generalization (training
  loss 0.02 to 0.04), not missing information;
- a regression averages the teacher's stops and walking into a crawl;
- a stop class trained with a shared gradient made the regression worse.

## Options and decisions

### What the student outputs

- **A. The plan, relative to the robot:** how far along the path to the target, the
  offset, and the speed limit. The node turns it into a route with the same `route()` on
  the leader's breadcrumb path, the path the baseline follows and the student sees.
- **B. A target point (x, y) in the robot's frame and a speed**, projected onto the path
  by the node. Closer to the input's frame, but not the rule program's interface.
- **C. A few waypoints**, as Learning by Cheating (Chen et al., 2019). More expressive,
  but the teacher's route is fixed by the three numbers; the rest is redundant.

**A.** The student and the rule program then decide the same thing in the same form;
only the inference differs. The teacher plans along the true trail, the student along
the breadcrumbs, which can lie 0.5 m to the side of it, and more where the leader
yielded. The label keeps the teacher's target where it is in the world: its point is
recorded and projected onto the breadcrumb path of the same row.

### Loss and standing still

The teacher stands still and walks in like states, and a regression averages the two
(ADR 0022, note of 2026-12-15).

- **A. Huber loss on the three standardized outputs.** Simplest; it crawls where the
  teacher stands.
- **B. A hurdle model.** A class, "standing still", by cross-entropy, and the
  regression trained only on rows where the teacher moves. Standing still is what
  `route()` already defines: a speed limit of 0, or a target nearer than 0.1 m. The
  class's gradient stops at its layer (`--detach-stop`). When driving, the class says
  stand and the plan's speed is 0; otherwise the regression's plan is used.
- **C. B with a shared gradient.** Measured under 0022: it made the regression worse
  (held-out 0.177 and 0.190 against 0.166 and 0.171).

**B.** Its threshold comes from the execution both sides share, not from a metric, and
the stop is executed by the same controller as the baseline's, not by cutting a command.
Huber with delta 1 and standardized outputs carry over from 0022, still untested against
mean squared error.

### The robot's own velocity

The rule program does not read it: its view of the robot is a position and a heading.
Under 0022 the teacher's command did depend on it, through RPP's velocity-scaled
lookahead, which is now shared.

- **A. Leave it out** (`--drop-velocity`).
- **B. Mask it in half of each batch**, as in 0022.
- **C. Both, compared.**

**A.** What the teacher does not read the student is not given. Kept, the velocity
would follow the last speed limit and invite copycat again. The rule program keeps a
little state, such as its last plan's speed when it judges whether a member gains on the
robot, which the past frames of the input partly give. An offline check measures that
copycat is gone (the output's response to the input velocity, as in 0022).

### Validation and acceptance

The acceptance is the requirements' (section 5.3) with the margins of ADR 0021: no
relative metric worse than the baseline, one or two clearly better, and the absolute
thresholds (ADR 0017), by `compare_methods`. Every decision uses the training seeds'
mean per episode and a paired bootstrap. No hand-written task logic follows the
network: layer 3 is shared, and the deadband of 0022 is dropped, its threshold having
been the metric's own. The share of each leader's stop, after its deadline, that the
robot is stopped within 20 m helps decisions, but does not judge.

- **A. A development set and a confirmation set.** Development: seeds 9000 to 9009 of
  S1 to S6 (60 episodes), for every decision. Confirmation: seeds 9010 to 9019 of S1 to
  S6 and 9020 to 9039 of S2 (100 episodes, about 40 of the leader's stops), run once on
  the checkpoint chosen to be frozen, and by the teacher and the baseline.
- **B. Development only.** It has been looked at many times; round 5's numbers were
  optimistic.
- **C. Phase 4 as the confirmation.** Its seeds run once; a failure there leaves no way
  back.

**A.** The development set chooses, the confirmation set gives an unbiased number.
Seeds 9000 to 9999 are never trained on.

### Rounds, seeds and the checkpoint frozen

- **A. 5 rounds, the last frozen.** No choice and no bias, but the last may be unlucky
  (round 6 under 0022 was worse than round 5 in nearly every metric).
- **B. 5 rounds, no early stop; one checkpoint chosen on the development set by a rule
  set now; the confirmation set run on it once.**
- **C. Stop on a trend.** Rounds differ by about the noise, so "no better" is hard to
  tell, and stopping early saves little.

**B.** Three training seeds per round; each seed's model drives a third of the next
round's episodes (seeds 1000 r to + 5, + 6 to + 10, + 11 to + 15; the held-out + 16 two
scenarios each). Round 0, behavior cloning on 300 teacher episodes, is validated but not
chosen. The rule: of the 15 checkpoints of rounds 1 to 5, the one with the most relative
metrics not worse than the baseline on the development set; on a tie, the fewer steering
reversals. If the confirmation fails, development goes on and the next confirmation uses
new seeds; a confirmation set is never run twice.

### The student of ADR 0022

- **A. Not carried on.** Its results stay in 0022's notes; no comparison is claimed.
- **B. Rerun under this protocol as an ablation**, end to end against the plan. Another
  night, and another round of analysis.
- **C. Compared on its existing numbers.** Different protocol, with the deadband: not a
  comparison.

**A.** End to end against the plan is left for after the project, with scenarios where
information matters more.

## Decision

Policy 1 outputs the rule program's plan, relative to the robot, and the same `route()`,
controller and safety filter as the baseline execute it; only inference differs. It is
trained as a hurdle model: a detached class for standing still, defined by `route()`,
and a Huber regression on moving rows, without the robot's own velocity in the input.
All data is collected again: behavior cloning on 300 teacher episodes, then 5 DAgger
rounds with three training seeds each. A checkpoint is chosen on 60 development episodes
by a rule set in advance and confirmed once on 100 other episodes against the
requirements' acceptance; then it is frozen for phase 4.

## Consequences

- The recorder keeps the teacher's plan, in shadow and when it drives: its target point
  in the world, its speed limit, and whether it stands still. The student node publishes
  a route and a speed limit to a controller node like the baseline's.
- Before collecting, an interface check: a node that passes the shadow teacher's plan,
  converted to the breadcrumb path as the labels are, to the student's execution must
  drive close to the teacher. Whatever it loses, the student cannot win back.
- About 12 hours of simulation per run of 5 rounds with three seeds, at the present
  speed, and 2 more for behavior cloning. Two episodes at once in the container may be
  faster; it is used only if late controller ticks, the largest gap between rows and the
  rows left out for their span do not get worse.
- Smoothness below the plan is the controller's, as for the baseline; whether learning
  can control better than RPP is not asked in phase 3. How residual RL acts, on the plan
  or on the command, is decided in phase 5.
- The student's problem under 0022 was generalization, and a new interface does not
  remove it: one trail, about 600 episodes, training loss far below held-out. Mirroring
  the input, regularization and more terrain come next, judged as above.
- Phase 4 is unchanged. S8, unseen terrain, matters more than before.

## Note (2026-12-17): the output is being revised to route points

The interface check in Consequences (the oracle, seeds 9000 to 9004 of S1 to S6, run on
2026-12-15, before lockstep, ADR 0024) went against the three numbers of option A. The
shadow teacher's decision, converted to the breadcrumb path and executed there, turned
4.3 to 5.7 times a minute, as much as the baseline (4.6) or more. The teacher's own
route handed to the same execution could not be told from the teacher (0.22 reversals a
minute, 1.19 s blocking), but for terrain interventions (0.23 a run, the map from point
clouds against the DEM). The teacher's lead is in the shape of its route, which three
numbers on the breadcrumbs do not carry.

The output is to become the route itself, provisionally 16 points evenly along it and
its length, with the speed limit and the stand class (`route_shape.py` on branch
`phase3/design2-wip`, the `route_points` experiment). Until this record is revised, the
code on main is option A: three numbers. The recorder keeps the routes handed to the
controller (`route`, `teacher_route`), since this note their first 24 m: the teacher's
longest in lockstep was 22 m, and the 16 m kept before held 98.6 % of its rows. So the
data of stage 4 serves either. The numbers above are from the asynchronous simulation
and are checked again in lockstep.

## Note (2026-12-19): the epoch chosen on the validation seeds

Round 1 of stage 4 (ADR 0025's output, three round-0 models driving 102 episodes) chose
its epoch on the held-out seed 1016 as 0022 left it: epochs 8, 1 and 1. Over the
epochs the validation seeds' loss fell from 0.16 to 0.09, while the held-out loss only
wandered (0.34 to 0.56, route error 1.1 to 1.8 m). The six held-out episodes were not
alike: S1 to S4 had route errors of 0.46 and 0.68 m (model r1_s0), S5 and S6 2.98 m.
In S5 and S6, driven by r0_s2, the leader stopped at 76.8 s and the student stood 25.8
m behind it from about 110 s to the end, its stand class over 0.5; the shadow teacher
asked all along for 5.8 m more at 1.0 m/s. The labels are right. About 2600 rows of
that one state were a fifth of the held-out set's moving rows, and the score
followed how long a route the network gave there (11 to 12 m against 5.8). The round's
models no longer stand in it (stand probability 0.01 to 0.31, speed 0.84 to 0.90),
which the route error does not show: in 8.8 % of the round's rows the student stood
still where the teacher would move.

0022 had moved the choice to the held-out seeds because the validation seeds' loss rose
as DAgger data grew (its round 3 stopped at epoch 1). Each choice has failed once.

- **A. The held-out seeds, as 0022 left it.** Six episodes a round; one state can fill
  them, as here.
- **B. The validation seeds, the held-out seeds reported; a best epoch under 5 stops
  for a discussion before the checkpoint drives.**
- **C. A fixed number of epochs.** Neither failure, but the number is a guess.
- **D. The two sets summed.** Each failure halved, and a ratio to choose.

**B.** 141,000 rows of the teacher's driving give a steady signal, as in round 0 (best
epochs 19 to 29); DAgger's gain is in the training data, which every epoch uses. The
bias towards the teacher's states is checked where it matters, by the development set's
driving. 0022's failure, if it comes back, shows as an early epoch and is caught by the
stop (`train.MIN_EPOCH`; the run exits with status 3). The held-out seeds stay out of
training and are logged each epoch.
