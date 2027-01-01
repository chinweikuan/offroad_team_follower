# 0025. The student outputs its route as points

Status: Accepted
Date: 2026-12-19

Supersedes ADR 0023 for what the student outputs, how it is trained to stand still and
how its output is executed. 0023's other decisions hold: the robot's own velocity left
out of the input, the development and confirmation sets, the rounds and the rule that
chooses the checkpoint, and the student of 0022 not carried on.

## Context

ADR 0023 has the student output the rule program's plan: how far along the path, the
offset and the speed limit, turned into a route by the same `route()` on the leader's
breadcrumbs. It rejected waypoints (its option C) because "the teacher's route is fixed
by the three numbers; the rest is redundant", and asked for an interface check before
collecting: a node passing the shadow teacher's decision to the student's execution must
drive close to the teacher, since whatever it loses the student cannot win back.

The check, run on 2026-12-15 before lockstep (ADR 0024), went against the three numbers
(0023's note of 2026-12-17). It was run again in lockstep on the development set (S1 to
S6, seeds 9000 to 9009, 60 episodes each), with an oracle in the student's place that
passes on the shadow teacher's decision in three forms, beside the teacher, the baseline
and the baseline on breadcrumbs smoothed by a moving average of 4 m:

| On the development set | In range | Blocking, s | RMS jerk | Reversals a minute |
|---|---|---|---|---|
| Teacher | 0.895 | 0.84 | 0.220 | 0.17 |
| Baseline | 0.898 | 1.82 | 0.414 | 3.61 |
| Baseline, breadcrumbs smoothed | 0.899 | 2.33 | 0.438 | 1.58 |
| Oracle, three numbers (0023) | 0.887 | 1.05 | 0.378 | 5.09 |
| Oracle, the teacher's route | 0.895 | 0.81 | 0.232 | 0.18 |
| Oracle, the route through 16 points | 0.895 | 0.81 | 0.237 | 0.17 |

Paired, by `compare_methods` and ADR 0021's margins:

- **Three numbers lose the teacher's lead, and more.** Against the baseline, the oracle
  reverses more, +1.48 [+1.12, +1.84] a minute: worse than the baseline. A student that
  learned the teacher's decisions perfectly would fail the acceptance through this
  interface. The three numbers place the route on the breadcrumbs, which lie 0.5 m
  beside the trail and more where the leader yielded; the teacher's lead is in the shape
  of its route on the true trail, which they do not carry.
- **16 points keep it.** Against the teacher's route itself, every metric is the same
  but reversals, -0.004 [-0.029, +0.012] a minute, and RMS jerk, +0.005 [-0.000,
  +0.010]. Against the baseline: RMS jerk -0.177 [-0.218, -0.136] and reversals -3.44
  [-3.70, -3.18], both clearly better; no metric worse. The remaining +0.017 in RMS jerk
  against the teacher is mostly there with the route as it is (+0.012): the student's
  execution, on the baseline's costmap and a step later.
- **Smoothing the breadcrumbs is not the teacher's lead.** Against the baseline, the
  smoothed one reverses less (-2.04 [-2.27, -1.80], clearly better), but its RMS jerk is
  worse (+0.025 [+0.001, +0.050]) and it blocks longer (+0.51 [+0.24, +0.81] s). The
  oracle with 16 points is clearly better than it in RMS jerk (-0.201) and reversals
  (-1.40), and blocks 1.52 s less. What the student is to learn is not a filter.

The oracle reads the shadow teacher's route from the same `decide` stage, before or
after the teacher's own decision of the step, so these runs are not repeatable in
lockstep (ADR 0024); the difference is a step of 0.05 s.

The teacher's routes, in the behavior-cloning episodes of stage 4: in every fifth of
them (146,612 rows), they start at the robot, within 1 cm; 4.3 m long at the median, 9.7
m at the 95th percentile, 21.9 m the longest; the teacher stands still in about 10 % of
rows. In all 300 (635,589 rows with a route), a route starts backward in 0.45 %, in 58
episodes; the robot then backs away from the leader (ADR 0018).

## Options and decisions

### What the student outputs

- **A. 15 points in the robot's frame, the route's start being the robot**, evenly
  spaced along the route to its end, and the speed limit: 31 numbers. The route's length
  is the points'.
- **B. 16 points and the route's length**, as the interface check's node took them. The
  first point is always the robot, and the length repeats the points: the network may
  give the two apart, and the node must then choose.
- **C. The shape at unit length and the length.** Separates where from how far, but
  weighs a short route's shape as much as a long one's, where the same fraction is a few
  centimetres.

**A.** Its error is in metres, as the controller sees it, and the route it gives is the
one the interface check executed through 16 points.

### Standing still

- **A. The hurdle model of 0023.** A class, standing still, by cross-entropy, its
  gradient stopped at its layer; the regression, 30 coordinates and the speed limit,
  standardized, by Huber loss with delta 1, trained only on rows where the teacher
  moves. Standing still is what `route()` defines: a route shorter than 0.1 m, or a
  speed limit of 0. When driving, the class says stand and the route is empty; otherwise
  the regression's route is used.
- **B. The regression alone, standing when its route is shorter than 0.1 m.** The
  teacher stands and walks in like states, and a regression averages the two into a
  short route: a crawl (ADR 0022, note of 2026-12-15).
- **C. A with a shared gradient.** Made the regression worse under 0022.

**A.** Standing and walking are two behaviours, not two ends of one: only a class keeps
them apart, and changing the output from three numbers to points does not change that.
The stop is then executed by the same controller as the baseline's, with an empty route
and a speed limit of 0, not by cutting a command.

The regression's loss is the mean over the 30 coordinates plus the speed limit's: the
route and the speed count as one each. Averaging the coordinates first keeps the route's
weight from the number of points, which is a choice of representation: 32 points would
otherwise weigh the route twice as much. Averaging all 31 outputs would leave the speed
limit a 31st. One to one is a choice, untested against others, as Huber with delta 1 is:
a time to turn the speed's error into metres (RPP's 1.5 s of look-ahead), or a ratio
tuned on the development set, which needs several training seeds per ratio. Training
reports the route's and the speed's errors apart, to show which is learned worse.

### Execution

- **A. As the interface check:** the points put in odom with the robot's pose at the
  decision, the robot's place first, joined by straight lines every 0.05 m, each pose
  facing along its segment, to the baseline's RPP controller with the speed limit; the
  costmap and the safety filter as for the baseline.
- **B. A, smoothed by a spline.** Rounder at the points, untested, and a layer between
  the student and the execution the baseline does not have.
- **C. Drawn towards the breadcrumbs**, against a route through an obstacle. That is
  what lost the teacher's shape with three numbers; obstacles are the costmap's and the
  safety filter's, as for the baseline.

**A.** RPP follows a carrot on the route, 0.4 to 1.5 m ahead, and backs up when it is
behind the robot (`allow_reversing`); it does not turn to the poses' heading
(`use_rotate_to_heading: false`). So a pose facing along its segment, backward when the
route goes back, differs from `route()`'s, which faces along the path, without changing
the command: the robot backs up in 0.52 % of moving rows with the 16 points, 0.52 % with
the teacher's route and 0.51 % for the teacher.

### The three numbers in the code

- **A. Removed from the student; the decisions still recorded.** The labels on the
  breadcrumbs, the student's `route()` and the oracle of three numbers go.
  `oracle:=true` passes on the shadow teacher's route through 15 points: the interface
  check. The recorder still keeps the rule program's decision (`plan`, `teacher_plan`),
  cheap and useful to analysis.
- **B. Both outputs, by a parameter.** Two sets of labels, heads, node paths and tests,
  for an output found wanting in both simulations.
- **C. A, and the decisions not recorded.** Saves little, loses the record of why the
  teacher stood or went where it did.

**A.** The three numbers stay in this record, in 0023 and in git: PR #55, and branch
`tmp/b16-check` for the interface check in lockstep.

### The experiments of 2026-12-15

`oracle_on_own_path`, `oracle_route` and `smooth_route` were left in the code, marked as
experiments, to be settled.

- **A. Removed; the results recorded here.** `oracle_route` becomes `oracle:=true` (with
  the 16 points, now 15 and the robot); `oracle_on_own_path` and `smooth_route` go.
- **B. `smooth_route` kept, the smoothed baseline a second reference in the
  acceptance.** The requirements and ADR 0011 would change, and every evaluation run
  another method, which is worse than the baseline in RMS jerk.
- **C. Kept until later.** They answer no open question.

**A.** Each experiment has answered its question, and its numbers are in this record:
the teacher's route and the 16 points keep the teacher's lead, and smoothing the
breadcrumbs does not give it. Code marked as an experiment in the rule program's path,
run by the baseline in every episode, would only invite the question whether it is on.

## Decision

Policy 1 outputs its route: 15 points in the robot's frame, evenly spaced along it from
the robot to its end, and a speed limit. It is trained as a hurdle model, a detached
class for standing still, as `route()` defines it, and a Huber regression on moving
rows. The node puts the points in odom, joins them every 0.05 m and gives the route and
the speed limit to the baseline's RPP controller; the costmap and the safety filter are
the baseline's. The oracle passes on the shadow teacher's route the same way. The three
numbers of ADR 0023 and the experiments of 2026-12-15 leave the code.

## Consequences

- The label of a row is the teacher's route, from the recorder: `route` where the
  teacher drives, `teacher_route` where it is in shadow. It is put in the robot's frame
  of the row and taken at 15 points along it. The recorder keeps a route every 0.25 m,
  so its last stretch, up to 0.25 m, is not kept; the label extends the last kept point
  along its segment to the route's recorded length; a moving route under 0.25 m keeps
  one point and no direction, and its row is left out (0.08 % of rows in stage 4). In
  lockstep the route and the decision of a tick are stamped the same as their row; the
  decision gives the speed limit and standing still. A route longer than 24 m is cut
  there; none was in stage 4. The rows' rules of 0023 hold with the route's stamp in
  place of the decision's: a row more than 110 ms from it is left out, an episode whose
  median lag is over 20 ms is refused.
- The labels are no longer on the breadcrumbs. The student sees the breadcrumbs and
  learns a route on the true trail: what the teacher knows and it must infer. The
  difference was in its input before, and in its labels' projection.
- The data of stage 4 serves as it is: the recorder kept the routes since PR #55, and 24
  m of them since PR #56.
- The student no longer publishes a decision (`decision`); the recorder's `plan` is
  empty in its episodes, `route` holds what it gave the controller.
- A route through 15 points is a polyline: against the teacher's route, through RPP's
  carrot, it added 0.005 to RMS jerk. A spline, if ever, is decided against this
  record's numbers.
- How far the student's route lies from the breadcrumbs can be measured in evaluation;
  it does not judge.
- The development set has now also chosen the interface. The confirmation set, run once
  on the frozen checkpoint (0023), stays unbiased.
- 0023's time estimates predate lockstep. In lockstep, six episodes side by side take
  about 85 to 95 s each of real time: 60 episodes in about 1.5 hours, the 300 of
  behavior cloning in about 7.

## Note (2026-12-19): the oracle with this record's code

The numbers above came from the experiment's code (16 points on the teacher's route,
starting where it starts). The oracle of the code that implements this record (15
points from the robot, `1887f0a`) ran the development set again in lockstep: 60
episodes, no failure, no stage gave up waiting.

| Paired, 60 episodes | 16 points | This code | Difference [95 % CI] |
|---|---|---|---|
| In range | 0.8945 | 0.8945 | +0.00002 |
| Blocking s | 0.808 | 0.813 | +0.005 [−0.003, +0.017] |
| RMS jerk | 0.237 | 0.235 | −0.002 [−0.006, +0.001] |
| Reversals/min | 0.174 | 0.182 | +0.009 [0, +0.022] |

Correct stops, interventions and stuck events are equal. 58 episodes reversed as often
as before; S2 9002 and S6 9006 once more each. With the 16 points as the baseline, ADR
0021's rule judges that worse (margin 0.017, the CI reaching 0.022), at ×0.5 too, not
at ×1.5. It is the oracle's own unrepeatability in lockstep (0024), not a difference
of the code; the rule is meant for a method against a baseline.

What it shows for later: a baseline that reverses nearly never has a reversal margin
of about two reversals in 60 episodes. A student compared with the teacher (0.170 per
minute) meets the same.

Against the others, this code's oracle stands where the 16 points stood: against the
baseline, RMS jerk −0.179 [−0.220, −0.140] and reversals −3.43 [−3.69, −3.16] per
minute, both clearly better, and 1.0 s less blocking; against the teacher, RMS jerk
+0.015 [+0.004, +0.028], judged worse (the 16 points: +0.017 [+0.005, +0.031]). This is
the cost of following RPP's carrot (Consequences): a student on this interface does not
drive smoother than this oracle. Data: `offroad_data/stage4/b16_*`.

## Note (2026-12-24): the student reverses its steering in close following

The confirmation set (0023, note of 2026-12-23) found the student reversing its steering
10.1 times a minute against the baseline's 4.1. Two thirds of it comes from close
following, the robot near its set point behind the leader with a route under 1 m: in the
22 of the 80 episodes where the baseline spends over 30 % of its moving rows so, the
student's median is 26.2 a minute (the baseline's 4.5); in the other 58, 3.0 (4.0). The
development set has one such episode in 60, which is how it chose a checkpoint that
fails there. Two causes were found and fixed in training; neither ends it (the note of
2026-12-25).

The route's loss let short routes be loose. Each output is standardized by its spread,
and the far points' is large: a few centimetres at the end of a 0.5 m route cost almost
nothing, though RPP steers to that end. In plain terms: an error at the end of a short
route now costs more than the same error at the end of a long one, as it does to RPP.
The floor L is the length below which a route counts no more: without it, a route of a
few centimetres would outweigh everything else. `train.py --route-floor L` weights each
route's loss by 1 / max(its length, L), over that weight's training mean. With L = 0.4
m, on the teacher's states of the confirmation set (never trained on), the bearing error
of the point RPP steers to on 0.5 to 0.8 m routes, mean over three seeds: 8.9 to 6.6
degrees, its 90th percentile 20.5 to 13.7; longer routes the same or slightly better.
The far end's position is the cost (8 m routes and over: 0.21 to 0.30-0.35 m), which RPP
does not steer by.

The network depended on the order of the member slots. The slots go by member id, and an
episode draws the ids' places in the file at random, so the order means nothing; yet on
the same states, only reordering the slots moved the error of S1 9011 between 3.9 and
15.2 degrees (median), and putting 9014's member behind the robot in 9011's slot nearly
doubled 9014's (6.2 to 11.2). Close following in training came from few teams: 9011's
arrangement of slots, from one seed. In plain terms: in training, which of the three
slots holds which member is drawn anew for every example, so the network cannot tell
members apart by their slot and must use what each member does (where it is, whether it
is seen). `train.py --shuffle-members` gives each example its slots in a random order,
the same in every frame, with the inputs' statistics pooled over the orders. With the
floor, three seeds: the error on 0.5 to 0.8 m routes 6.6 to 3.4 degrees (mean), its 90th
percentile 13.7 to 6.9, no longer depending on the order (S1 9011: 1.7 to 5.4 over the
three seeds and six orders); validation, against neither: route 0.19-0.21 to 0.16-0.18
m, speed limit 0.041-0.047 to 0.028-0.030 m/s, stand recall 0.24-0.33 to 0.30-0.42.

- A. Keep `--shuffle-members`: the order carries nothing, and every offline and
  validation number improved.
- A. Keep `--route-floor`: it helps where RPP steers at the cost of points it does not;
  0 by default, so nothing trained before changes.

The confirmation set has now been used to diagnose, so it is no longer unbiased; the
next confirmation uses new seeds (0023). Data and the steps:
`offroad_data/stage4/NOTES.md`, 12-24.

## Note (2026-12-25): close following asks this interface for millimetres

In closed loop on the 22 close-following episodes, with both fixes of the note of
2026-12-24 (the route loss weighted for short routes, and the member slots shuffled) the
student still reversed 18.0 times a minute (the floor alone 18.9, before both 26.2; the
baseline 4.5).

What it is not. The route changes from one decision to the next far more than the
teacher's (its bearing 1.5 degrees a row against 0.03), but smoothing it (each point
averaged with the last route at the same distance along it, weight 0.7) cut that by 40 %
and left the reversals at 17.5. A first smoothing, by index, fell behind the leader (16
m against 11) and so out of close following: its fewer reversals did not count. Not a
frame mismatch from the perception delay: the observation, the label and the node use
the same row's pose.

What it is. RPP steered by each route on the teacher's own states, offline, with the
teacher driving (no drift possible): by the teacher's route through the 15 points, 0.5
reversals a minute; by the shuffled student's, 9.8. With a route shorter than the
lookahead, RPP steers to its end, d m ahead; an error of e rad there turns the robot by
about 2 v sin(e) / d. At 0.6 m/s and 0.5 m, 2.5 degrees, the student's median error,
is 0.1 rad/s, the reversal's threshold; staying under 0.03 rad/s needs about 0.7
degrees, 6 mm at the end of a 0.5 m route. The teacher's geometry is that precise; a
network is not. This record's oracle passed the teacher's routes exactly, so it could
not show the sensitivity.

Tried, not kept:

- Extending a short route along its last segment to 1.2 m, for the teacher and the
  student alike: offline, the reversals halve (9.8 to 5.1) and the teacher's turn moves
  by 0.01 rad/s. The last segment carries the student's error too. And RPP slows within
  0.6 m of a route's end, which is how the teacher's short routes slow the robot; not
  tried in closed loop.
- A steering term in the loss, the curvature 2 y / d^2 at the teacher's carrot: by share
  of the route, then by distance along it. Both times the network lengthened the short
  routes (0.57 m to 1.4-2.5 m), steering to a farther point instead of a better one,
  and the length is what slows the robot; the route and the stand class got worse.
  Its code, and the smoothing's, are not committed (a copy in
  `offroad_data/stage4/patches/`).

Open: how the student steers in close following. The ways seen so far: the controller
given a farther point with the slowing kept through the speed limit; an output for the
steering itself in close following; or the same interface with more close-following
data and a development set that has it. Each changes this record or 0023; to be
decided before more DAgger.
