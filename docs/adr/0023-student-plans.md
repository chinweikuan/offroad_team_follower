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

## Note (2026-12-20): DAgger run both ways, the epoch chosen and fixed

Round 3's first model (r3_s0) stopped at the check: best epoch 4, the run exited with
status 3. The other two chose epochs 9 and 6. The best epochs had fallen round by round
(19 to 29, 12 to 20, 9 to 14, 4 to 9). Part of that is the epoch growing with the data
(690 steps in round 0, 1340 in round 3): at their best epochs the models had taken 13k
to 20k steps in round 0, 10k to 16k in round 2, and 12k and 8k for r3_s1 and r3_s2.
r3_s0's 5.4k is half of that, and the rest is noise. From round 1 on, the validation
loss reaches a plateau (0.080 to 0.088 at its lowest in every round) and jumps 0.005
to 0.010 from one epoch to the next (the median). Epoch 4 (0.0835) was a low jump; the
lowest from epoch 5 on was 0.0872, 0.004 above it. With patience 5 an early low jump
ends the run.

r3_s0 was run again for all 30 epochs, its curve only looked at (the first 9 epochs
were the same to the last digit: training on the Mac repeats):

| epochs | validation loss | its sd | route error | stand loss | held-out loss |
|---|---|---|---|---|---|
| 5 to 10 | 0.0955 | 0.0058 | 0.237 m | 0.236 | 0.300 |
| 11 to 20 | 0.0879 | 0.0039 | 0.227 m | 0.242 | 0.283 |
| 21 to 30 | 0.0890 | 0.0025 | 0.215 m | 0.252 | 0.260 |

The loss does not rise over 30 epochs; the route error and the student's own states'
loss keep falling, and the jumps shrink. The stand class's loss rises a little and its
false stands with it (0.012 to 0.013 and 0.015; recall 0.25 to 0.31 throughout): the
class begins to overfit. With patience 30 the lowest epoch would have been 19: on the
plateau, which epoch is lowest is close to chance.

- **A. Keep epoch 4.** The rule as written; the round's weakest stand class (recall
  0.18 against 0.25 and 0.30).
- **B. Choose among epochs 5 and later.** It leaves rounds 0 to 2 as they were (all
  nine models' lowest epoch is 5 or later), but it was written after r3_s0 stopped.
- **C. A longer patience for r3_s0 alone.** The round's models trained differently.
- **F. Run every epoch and keep the last (`train --last`, 30 epochs).** No choice, so
  no noise in it and no rule to change after the fact; the stand class's slow rise
  kept.

**Both A and F, each to round 5.** Changing the rule in the middle would leave one way
half done; run in full, the two are a result on whether the epoch's choice matters to
DAgger. Both rules are fixed here, before any of their rounds drive:

- A: the epoch chosen on the validation seeds, patience 5; an exit with status 3 is
  accepted and logged, not discussed (r3_s0 drives with epoch 4).
- F: from round 1 on, every model trains 30 epochs and keeps the last; F's rounds 2
  to 5 are collected by F's models. Round 0 and round 1's data are shared: round 0 is
  validated and not chosen, and its development set runs and round 1 were driven by
  its models.

Both use the same seeds in each round (1000 r to 1000 r + 16), so their rounds pair.
The development set then has 30 checkpoints. The rule that chooses among them is fixed
before the development set runs; the confirmation set is run once, on the one chosen.

## Note (2026-12-21): both ways run, and the choice among their checkpoints

Both ways reached round 5 by 20:56 on 12-21. On the way:

- A's r4_s1 and r4_s2 crashed in training: on the Mac's GPU (MPS) the Huber loss of no
  rows fails, and with 1,600,513 rows the epoch's last batch was one row, standing. Round
  5's 64 episodes those two models should have driven failed with no model. `losses()`
  now gives a batch of stands only a decision loss of 0, the same to the bit on any
  other batch, so no model trained before changes. The two were trained again with it,
  their 64 episodes collected again, and A's r5 trained on the whole round.
- Exits with status 3 under A, accepted as fixed above: r3_s0 (epoch 4) and r4_s2
  (epoch 2). A's r5 chose epoch 5 three times.
- Two of A's round-4 episodes were not saved: Gazebo's clock never left 0 (S5 4014,
  held-out S4 4016; ADR 0024, note of 2026-12-21). Not run again: A's round-4 training
  had begun on the 100 saved when they were found, and with them its r4, round 5 and r5
  would all have had to be done again, for one training episode in 101. A's round 4 has
  these two fewer than F's.

In the rounds' own driving (the same seeds for A and F in each round), the two ways
were close: round 5 had 1 and 0 failures, a share in range of 0.90 and 0.91, correct
stops 0.66 and 0.64. Both reversed more each round (F 4.4, 4.5, 5.9, 7.9 a minute; A
4.3, 4.3, 5.8, 7.3), against 3.61 for the baseline and 0.17 for the teacher.

The development set then has 30 checkpoints, rounds 1 to 5 of each way, three seeds
each.

- **A. All 30 by the rule above (the most relative metrics not worse than the baseline,
  then the fewer reversals).** The rule as written; more candidates make the winner's
  development numbers more optimistic, which the confirmation set is for.
- **B. Only F's 15, A's for comparison.** F's rule had no change after the fact, but
  that A is the less clean was seen in the night's trouble, and its models drove as
  well as F's.
- **C. Each way's best by the rule, then the two by it.** The same winner as A but for
  ties.
- **D. A shorter screen first (18 episodes each, the best 6 to the full set).** About
  22 hours instead of 50, but a good checkpoint can fall to the screen's noise.

**A.** It keeps both ways eligible, as running both was meant to, and the rule as it
was; the confirmation set, run once on the one chosen, gives the number reported. Each
way's best and its 15 checkpoints' spread are reported side by side: whether the
epoch's choice matters to DAgger.

## Note (2026-12-23): the development set, and the checkpoint chosen

The 30 checkpoints each drove the development set (60 episodes) in lockstep with a
perception delay of 0.1 s, compared in pairs with the baseline. Ten episodes had ended
by the real-time timeout and been saved as failures (ADR 0024, note of 2026-12-23); run
again, all ended normally, and the ranking did not change.

The rule chooses **f30_r5_s2**, F's round 5, seed 2: 5 of the 9 relative metrics not
worse than the baseline; f30_r5_s1 also has 5, with more steering reversals (5.17 a
minute against 4.09). At the margins times 1.5 it is first again (6 of 9); at times 0.5
every checkpoint has 1 or 2, and the order says nothing.

Each way's checkpoints, the number of relative metrics not worse (three seeds a round):

| Round | A (epoch chosen) | F (30 epochs, the last) |
|---|---|---|
| 1 | 1, 1, 1 | 2, 2, 2 |
| 2 | 2, 2, 1 | 2, 2, 2 |
| 3 | 1, 2, 4 | 4, 3, 4 |
| 4 | 3, 4, 4 | 3, 2, 4 |
| 5 | 4, 4, 3 | 4, 5, 5 |

Both improve with the rounds, and failures fall from up to 8 in 60 episodes in round 1
to 0 to 3 from round 2 on. F's best is one metric above A's, within what one metric's
interval moves between seeds; that the epoch's choice matters to DAgger is not shown.

No checkpoint passes. The correct stop rate and RMS jerk are worse than the baseline in
all 30, people interventions in 29, steering reversals in 29. The chosen one: correct
stops 19 of 21 evaluated against the baseline's 20 (the interval wide with 21 stops),
people interventions 0.12 an episode against none, RMS jerk 0.65 against 0.41,
reversals 4.09 a minute against 3.61; the teacher on the same seeds has 20 of 21,
none, 0.22 and 0.17. The one checkpoint clearly better in reversals, A's r4_s2 (2.12 a
minute), is the one trained 2 epochs, and it is worse in five other metrics.

The confirmation set is run once on f30_r5_s2, with the baseline and the teacher on the
same seeds, as decided: it gives the unbiased number of this phase. Since the
development set already shows it worse in four metrics, it is expected to fail; then,
by the rule above, development goes on and the next confirmation uses new seeds.

## Note (2026-12-23): the confirmation set

Run once on f30_r5_s2, with the baseline and the teacher, on the seeds listed above:
80 episodes each. The "100 episodes" beside the list was an arithmetic slip; the list
and its "about 40 of the leader's stops" (44 evaluated) are what was meant, and nothing
was added once the results were seen. All episodes were saved and ended normally.

The student fails the acceptance: 6 of the 9 relative metrics are worse than the
baseline (5 at the margins times 1.5), none clearly better.

| Metric | Baseline | Student | Teacher |
|---|---|---|---|
| In range | 0.90 | 0.86 | 0.94 |
| Someone behind | 0.90 | 0.83 | 0.92 |
| Correct stops (of 44) | 39 | 34 | 40 |
| Blocking events an episode | 0 | 0.06 | 0.03 |
| RMS jerk | 0.41 | 0.73 | 0.25 |
| Steering reversals a minute | 4.1 | 10.1 | 0.20 |
| Stuck events an episode | 0.09 | 0 | 0 |

It is worse here than on the development set (4 worse there), as choosing 1 of 30 on
the development set leads one to expect, and most in reversals: the median episode
reverses as often as the baseline's (4.2 a minute), but 26 of the 80 episodes reverse
more than 10 times a minute (up to 50), in every scenario, against 5 of 60 on the
development set and none of the baseline's. Why is not yet known.

By the rule above, development goes on, and the next confirmation uses new seeds.
