# 0026. Short routes extended before the controller, for every method

Status: Rejected (its check failed: the note of 2026-12-25)
Date: 2026-12-25

Amends ADR 0025's execution, for every method that hands a route to RPP: the baseline,
the teacher, the oracle, the student, and later the RL policy. What the student outputs,
its labels and its training do not change.

## Context

ADR 0025's notes of 2026-12-24 and 2026-12-25 found the student reversing its steering
in close following: the robot near its set point behind the leader, its route under 1 m
(0.5-0.6 m at the median). With both fixes of 2026-12-24 it still reverses 18.0 times a
minute on the 22 close-following confirmation episodes (the baseline 4.5, the teacher
none).

A short route is not wrong: it is the teacher's route to its set point, and it says the
robot is nearly there. The fault is how RPP executes it. RPP steers to a carrot
clamp(|v| x 1.5 s, 0.4, 1.5) m ahead (offroad_control's rpp.yaml); on a route shorter
than that, to the route's end, d m ahead, and an error of e rad there turns the robot by
about 2 v sin(e) / d. At 0.6 m/s and d = 0.5 m, 2.5 degrees is 0.1 rad/s, the reversal's
threshold; staying under 0.03 rad/s needs 0.7 degrees, 6 mm at the end. The teacher's
geometry is that exact; a network's output, or a route planned from noisy sensing, is
not. Offline, RPP steered by each route on the teacher's own states: by the teacher's
route 0.5 reversals a minute, by the shuffled student's 3.8 / 7.7 / 9.8 (seeds 0 / 1 /
2).

The teacher slows in close following mostly by its speed limit, which already controls
the gap (offroad_follower `follow_speed`: the leader's progress plus a gain times the
gap error). RPP's own slowdown near a route's end (`approach_velocity_scaling_dist`, 0.6
m) adds the rest: on the 22 episodes the teacher's speed is 0.88 of its limit at the
median on 0.4-0.6 m routes, 1.00 on longer ones.

The current execution (RPP and its settings) was tuned with the baseline in phase 1 (ADR
0008). This change comes from diagnosing the student on the confirmation set, so it must
not favour the student: it is judged on all methods alike, and on new seeds.

Data and scripts: `offroad_data/stage4/NOTES.md` and `analysis/`, 12-25.

## Options and decisions

### Where the sensitivity is treated

- **A. In the execution:** give RPP a farther point on short routes, keeping the
  slowdown that the route's shortness gave.
- **B. In the student's output:** in close following the network outputs its steering
  itself. A second output mode with a switch between them, and a return to the direct
  control output ADR 0025 left.
- **C. In the data:** the same interface with more close-following episodes, and a
  development set that has them. The shuffled student is already at 2.5 degrees at the
  median; 0.7 asks it to be over three times as precise, a matter of the controller's
  gain, not of data.

**A.** It treats the cause, the gain, rather than asking a network for millimetres, and
offline it halves the reversals. C's development set with close following is needed in
any case, and is decided apart.

### Who it applies to

- **A. Every method that hands a route to RPP.**
- **B. The student only**, as part of its method.

**A.** The rule is not about the student: a controller should not turn a small error at
a short route's end into a swing. Offline on the baseline's own states (22 episodes,
`baseline_replay.py`), its replayed reversals (6.0 a minute, against 5.5 by its recorded
command) fall to 4.9 with the routes extended, -18 %, no episode worse; the student's by
48 %. The baseline's reversals there mostly have another cause, not looked into. So the
change helps the student far more, which is said here: under B the student would win by
an execution the baseline is denied.

### The slowdown

Extended, a short route no longer makes RPP slow near its end.

- **A. Nothing in its place:** every method about 12 % faster within 0.6 m of a route's
  end.
- **B. The student's speed label as the teacher's actual speed:** only the student gets
  the slowdown back, and the label takes in the drive's lags.
- **C. The slowdown applied before the extension**, as RPP applies it: the speed limit
  times the straight distance to the route's end over 0.6 m when the route ahead of the
  robot is under 0.6 m long, and not under 0.05 m/s (Nav2 Jazzy
  `approachVelocityConstraint`, `min_approach_linear_velocity`), recomputed every tick
  as RPP does; then the extended route to RPP, whose own slowdown no longer acts.

**C.** Every method's speed stays as it was, the label and the network unchanged. The
slowdown depends on the route's length, whose error a speed bears in proportion (3 cm at
0.5 m, 6 %), not by 1 / d as the steering.

Found implementing it: where the robot is on the route follows RPP's path handler (the
nearest pose within `max_robot_pose_search_dist` along the route, from the one found
the tick before, not the last pose), so the slowdown starts where RPP's would. It acts
on the speed limit, before RPP's slowdown for curvature, not after it as in RPP; the two
differ only where both act, a turn under 0.9 m radius near a route's end, by RPP's 0.25
m/s floor for curvature. A route not extended keeps RPP's own slowdown alone, so it is
never slowed twice.

### How far

- **A. To `max_lookahead_dist`** (1.5 m), read from RPP's parameters.
- **B. To 1.2 m.** Offline the same, as close following runs at about 0.6 m/s, a 0.9 m
  carrot; over 0.8 m/s the carrot passes 1.2 m and RPP steers to the end again.

**A.** No speed leaves RPP steering to a short route's end, and the length follows RPP's
settings rather than being a number of its own. Along the route's last segment, as
tested offline: that segment carries the route's error too, but halved the reversals.

Found implementing it: RPP takes the first pose at least the lookahead from the robot in
a straight line, so the route is extended until its end is 1.5 m from the robot in a
straight line, not until it is 1.5 m long; a route curving back is extended though
longer. It is extended once, as it arrives, not every tick: a route comes every 0.1 s,
in which the robot goes at most 0.1 m, so the end can be 1.4 m away as the next one
comes, and RPP steers to it only above 0.93 m/s, 1.4 m from the robot. RPP's own
`use_velocity_scaled_lookahead_dist` off, its `lookahead_dist` is the distance.

### Where in the code

- **A. In offroad_control's controller node**, where every method's route and speed
  limit reach RPP, behind a parameter, off by default.
- **B. In each method's node** (offroad_follower's, the student's), a shared helper.

**A.** One place, so every method, the RL policy too, runs the same execution by
construction. The recorder keeps the routes the methods publish, so the teacher's labels
stay its real routes; under B they would be the extended ones. Off by default, episodes
recorded before run again the same to the bit (ADR 0024); new runs turn it on for every
method in the episode launch.

### Not Nav2's fixed curvature lookahead

Nav2 Jazzy's RPP can steer by the curvature at a fixed distance X on the route, its last
segment projected beyond a short route's end (`use_fixed_curvature_lookahead`,
`curvature_lookahead_dist`, `interpolate_curvature_after_goal`), and keeps its slowdown
by the route as given: no code. But X is fixed on every route. Offline on the 80
confirmation teacher states (`curv_replay.py`): at X = 0.9 m, the close-following speed
times RPP's 1.5 s, the short routes gain as with the extension (s2 4.9 against 5.1), and
the teacher's turns on longer routes change (0.0025 rad/s at the median, 0.015 at the
90th percentile), its reversals there 0.20 a minute to 0.35; the default 0.6 m helps
short routes little and gives 1.10. The extension leaves longer routes as they were, so
the change stays where the fault is and every method elsewhere drives as before. X is
not chosen by these confirmation numbers in any case.

## Decision

In offroad_control's controller node, behind a parameter off by default: a route shorter
than RPP's `max_lookahead_dist` is extended along its last segment to it before RPP, and
RPP's slowdown near its end is applied to the speed limit beforehand by its own formula.
Every method that hands a route to RPP runs it, turned on in the episode launch for all.
The student's output, labels and training are unchanged.

## Consequences

- Checked in this order, each before the next:
  1. Unit tests of the extension and the slowdown; with the parameter off, recorded
     episodes run again the same to the bit.
  2. The teacher and the baseline on the development set with it on, paired with their
     runs without: the teacher not worse in any metric, as its routes are exact; the
     baseline's change recorded as it is.
  3. The shuffled students (seeds 0-2) in closed loop on the 22 close-following
     episodes: reversals well under 18.0 a minute, the speed and the stops not worse.
     These episodes have been used to diagnose: this tells whether it works, not how
     well.
  4. The students on the development set against the baseline with it on, by ADR 0021's
     rule: whether DAgger goes on.
- Every number before this record is of the old execution: the baseline's and the
  teacher's development and confirmation runs are not compared with runs that have it.
  The next confirmation uses new seeds (ADR 0023) and all three methods with it.
- The development set still has one close-following episode in 60; adding them is open.
- The student needs no retraining for the change: its labels are the teacher's routes as
  published, unextended.
- If step 2 or 3 fails, this record is revisited before anything is built on it.

## Note (2026-12-25): rejected, step 3 failed

Implemented as decided (offroad_control `extend_short_routes`, `short_route.hpp` with 11
unit tests; uncommitted, a copy in `offroad_data/stage4/patches/adr26_2026-12-25/`).
Step 1 passed: off, a teacher and a student episode ran again the same to the bit (47
arrays each). Step 2 was put after step 3, the check that decides, as it takes 35
minutes against 3 hours.

Step 3, the shuffled student seed 2 on the 22 close-following episodes, against the
same model without it (ADR 0025, note of 2026-12-25):

| 22 episodes | Without | With | Baseline |
|---|---|---|---|
| Reversals a minute, median | 18.0 | 17.6 | 4.5 |
| Reversals a minute, mean | 22.7 | 17.1 | |
| Correct stops | 10 of 11 | 7 of 11 | 11 of 11 |
| Stuck events | 0 | 1 | 0 |
| Blocking events | 0 | 1 | 0 |

The worst episodes fell (40.5 to 18.7 a minute, 28.7 to 7.2), 17 of 22 reversed less, 5
more, and the median did not move. By the criteria above it fails: the reversals are not
well under 18.0, and the stops are worse.

- The student's own states are not the teacher's. In closed loop its routes at the
  reversals are 0.3 to 0.4 m long, shorter than the 0.5 to 0.8 m of the offline replay
  on the teacher's states, and there it reverses 39 to 49 times a minute on short
  routes even extended (offline on its recorded states: 18.5 to 14.9 a minute, -19 %,
  against -48 % on the teacher's). The direction of the extension does not matter: five
  ways gave the same.
- In one episode RPP found a collision ahead 884 times and gave no command, and the
  robot was stuck: RPP checks the command's arc up to the carrot, and the carrot farther
  on an extended route, the check reached farther.
- Three stops were lost; not looked into. Possibly the carrot beyond the route's end
  takes the robot past the set point where RPP stopped at it.

So lowering RPP's gain on short routes does not remove the student's reversals in its
own states, and it changes the execution beyond the steering (the collision check, the
stops) for every method. The question of ADR 0025's note of 2026-12-25, how the student
steers in close following, is open again. Data: `offroad_data/stage4/NOTES.md`, 12-25.

