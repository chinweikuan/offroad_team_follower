# 0027. A DAgger round aimed at close following

Status: Accepted; its check failed (the note of 2026-12-28)
Date: 2026-12-26

Amends ADR 0023 for the seeds of one round and the development set. 0023's other
decisions hold, and ADR 0025's interface is kept.

## Context

The student failed the confirmation set (ADR 0023, note of 2026-12-23), most in steering
reversals, and those come from close following: the robot near its set point behind the
leader, its route under 1 m (ADR 0025, notes of 2026-12-24 and 2026-12-25). With the
route floor and the shuffled member slots (0025, note of 2026-12-24), the student still
reverses 18.0 times a minute (median) on the 22 close-following confirmation episodes;
the baseline 4.5. Extending short routes before RPP did not end it (ADR 0026, rejected).

The shadow teacher run beside the student on those 22 episodes (2026-12-25; it changed
nothing of the student's driving, checked to the bit) shows where the fault is. On the
rows where the student moves with a route under 1 m (33.6 minutes):

| On the student's own states | Student | Teacher |
|---|---|---|
| Route length, median | 0.61 m | 0.61 m |
| Bearing of RPP's carrot, change a row, median / 90th percentile | 1.52 / 8.10 deg | 0.41 / 1.40 deg |
| Reversals a minute, RPP replayed on the route | 45.8 | 5.1 |

The two bearings differ by 6.2 degrees at the median, against 2.5 offline on the
teacher's own states. So the states the student reaches can be answered: the teacher's
routes there are as short, and RPP drives them with few reversals. The student has not
learned them. The baseline, with the student's sensing, plans routes that RPP drives
with 6.0 reversals a minute in close following (ADR 0026), so the inputs are not too
noisy for a steady route.

Close following in the training data came from few teams: 136,947 moving rows with a
route under 1 m, but 9011's arrangement of member slots from a single seed (5016), the
others from 2 to 4 seeds each. And the development set has one close-following episode
in 60, which is how it chose a checkpoint that fails there.

Data and scripts: `offroad_data/stage4/NOTES.md` and `analysis/`, 12-24 to 12-26.

## Options and decisions

### Where to go

- **A. A DAgger round aimed at close following:** the student drives teams that follow
  closely, the shadow teacher labels, and the data is added.
- **B. Another output in close following**, tied to the steering or steadier than the
  route's points. It changes ADR 0025, and the diagnosis says the states can be
  answered.
- **C. Accept it**, as a known issue, and go on to phases 4 and 5. Close following is a
  core case of following; the student would fail the reversals for good.

**A.** The fault is a learning error on the student's own states, which is what DAgger
is for, and the data has few close-following teams. Whether more data can take 6
degrees to about 1 is not known; the development set below measures it.

### How the seeds are found

Close following goes by the seed more than by the scenario: on the confirmation set,
seeds 9011, 9014 and 9019 followed closely in every scenario, and S2 had five more of
its own.

- **A. Screened with the student and the shadow teacher:** new seeds in one scenario,
  those that follow closely then in the others; the screening episodes kept as data.
- **B. A round as before**, new seeds not screened: close following no more often than
  now.
- **C. The close-following seeds of rounds 1 to 5 run again** with the present student:
  no screening, but no new teams.

**A.** New seeds bring new arrangements of the team, which the data lacks, and the
screening costs nothing wasted: its episodes are DAgger data like any.

### How many, and the rule

- **A. 60 seeds, 6000 to 6059, screened in S1.** About 18 expected to follow closely
  (3 of the 10 S1 seeds of the confirmation set), then on S2 to S6: about 150
  episodes, about 4 hours, a little over a round's size.
- **B. 30 seeds:** about 65 episodes, few new teams.
- **C. 100 seeds:** about 215 episodes, 5.5 hours.

**A.** As large as a round, far more of it close following, and C can follow if A
helps. Screened in S1, not S2: S2's extra close-following seeds were its own, and a seed
screened there may not follow closely elsewhere.

A seed follows closely when over 30 % of its S1 episode's moving rows (|v| > 0.2 m/s)
have the shadow teacher's route under 1 m: the confirmation set's rule (0025, note of
2026-12-24), with the teacher's route on the student's driving in place of the
baseline's. The student is the floor and shuffle student of seed 2
(`f30_r5_s2_floor04_shuffle`), which drove the diagnosis; it drives every episode of
the round, not a third each as in 0023, as there is one such model to start from. An
episode not saved or ended by the timeout is run once more: none of this round is
trained on yet. Seeds 6000 to 6059 are new; 1000 to 5016 were rounds 1 to 5, and 9000 to
9999 are never trained on.

### The development set

- **A. New evaluation seeds screened with the baseline** for close following, then run
  by the baseline and the teacher on S1 to S6: clean, and hours more.
- **B. The 22 close-following confirmation episodes added to the development set.**

**B.** The confirmation set has been used to diagnose and is no longer unbiased; its 22
close-following episodes were chosen by the baseline's driving, not the student's, and
the baseline's and teacher's runs exist. The development set is for decisions taken
again and again; only a confirmation set must not be seen.

The 60 episodes are judged by ADR 0021's rule as before, and the 22 reported apart, so
that neither dilutes or swells the other. The next confirmation set must have close
following: its rule, fixed before any result is seen, is decided when it is run.

### Training

- **A. F's round 6:** the data of f30_r5 (behavior cloning, rounds 1 to 5 of F) and
  this round's; as the floor and shuffle students: `--route-floor 0.4
  --shuffle-members`, 30 epochs, `--last`, seeds 0 to 2.
- **B. A, with close-following rows weighted or drawn more often.**
- **C. The seed 2 student trained on from where it is**, on the new data mostly.

**A.** One thing changed, the data, so that a change in the result is the data's. B can
follow if A does too little. The models to compare with are the floor and shuffle
students of the same seeds, not f30_r5 itself, which had neither.

### When it has worked

Decided before any result is seen:

1. On the 22 close-following episodes, each seed's round 6 model paired with the floor
   and shuffle student of the same seed: the reversals' difference, by
   `compare_methods`' bootstrap interval, below zero for at least 2 of the 3 seeds, and
   the correct stops, stuck events and blocking not worse. Against the baseline (4.5 a
   minute) reported, not required: from 18 to under 4.5 in one round is not expected.
2. On the development set's 60 episodes, by ADR 0021's rule against the baseline, not
   fewer relative metrics not worse than the floor and shuffle students have. They have
   not run the 60 yet and are run first.

## Decision

One more DAgger round, F's round 6, aimed at close following: seeds 6000 to 6059
screened in S1 with the floor and shuffle student of seed 2 and the shadow teacher,
those that follow closely run on S2 to S6, all kept as data; the student trained as
before on f30_r5's data and this round's, seeds 0 to 2. The 22 close-following
confirmation episodes join the development set, reported apart. It has worked if the
reversals fall on those 22 for two seeds of three without worse stops, and the 60 are
not worse.

## Consequences

- About 4 hours of collection, 1 to 2 of training, 1.7 to run the 22 with three
  models, and about 9 to run the 60 with six (round 6 and the floor and shuffle
  students).
- If it does not work: B of the training (close-following rows weighted), or B of where
  to go (another output), decided then.
- In 9011 the teacher stands while the student moves on a 0.42 m route (2026-12-25): the
  stand class, not this record's; more close-following data may help it, and it is
  looked at apart.
- The next confirmation set uses new seeds and must hold close following, by a rule set
  before it runs.

## Note of 2026-12-26: a second screening

The first screening, seeds 6000 to 6059 in S1, found 6 seeds that follow closely (6004
to 6007, 6032, 6048), not the 18 expected: 10 % of the seeds, against the 30 % of the
confirmation set's S1. With S2 to S6 they gave 90 episodes and 31,959 moving rows with
the teacher's route under 1 m, a quarter of the training data's, from 6 new teams.

**60 more seeds, 6060 to 6119, screened the same way**, and those that follow closely
run on S2 to S6: about 6 more seeds and 2.5 hours. The round is to bring close following
from many teams, and 6 teams are few; with them alone a round that fails would not say
whether the data was too little. The decision was taken on the screening's hit rate
alone, before any model was trained or evaluated on the round. The rule, the student
and the criteria are unchanged.

Data: `offroad_data/stage4/NOTES.md`, 2026-12-26.

## Note of 2026-12-28: the first criterion failed

The second screening found 12 seeds: 18 in all, 210 episodes, 120,811 moving rows with
the teacher's route under 1 m (the training data had 136,947). Round 6 trained on them
as decided (2,322,414 examples). Its models saved the working tree's unused
steering-term buffers (weight 0), which the committed student node does not load; the
first run on the 22 saved nothing, and the second ran the same weights without them.

On the 22, against the floor and shuffle student of the same seed (`compare_methods`,
95 % interval of the difference in reversals a minute):

| Seed | Before | Round 6 | Difference |
|---|---|---|---|
| 0 | 27.35 | 14.80 | -12.55 (-17.39, -7.97) |
| 1 | 24.14 | 25.47 | +1.33 (-2.53, +5.03) |
| 2 | 22.69 | 23.02 | +0.33 (-5.21, +5.66) |

One seed of three below zero, not two: **the round has not worked**, and the development
set's 60 were not run. Correct stops fell for all three (0.82 to 0.73, 0.91 to 0.64,
0.91 to 0.73; the intervals cross zero).

Offline, on the states the floor and shuffle s2 student reached on the 22, round 6 s2
changes its lookahead bearing from row to row less (90th percentile 8.1 to 4.0 degrees;
the teacher's labels 1.5), but driving, it reaches other states and reverses as often.
Every model stays 2.5 to 3 times the teacher's median change a row.

What follows is decided apart: training's B (close-following rows weighted), another
round on round 6's own states, or another output.

Data: `offroad_data/stage4/NOTES.md`, 2026-12-27 and 12-28.

## Note of 2026-12-28: round 7, on round 6's own states

Round 6 s2 steadied on the states another student reached, not on its own: the next step
DAgger takes. **Round 7**, as round 6 in all but what drives and which seeds: round 6 s2
drives with the shadow teacher; (a) the 18 close-following seeds on S1 to S6 (its own
states on the teams round 6 trained on), and (b) new seeds 6120 to 6179 screened in S1
by the same rule, those that follow closely on S2 to S6 (new teams). Round 7 is trained
on round 6's data and these, seeds 0 to 2, as before.

Decided before any result is seen: it has worked if, on the 22, round 7's reversals
against the floor and shuffle student of the same seed have the interval wholly below
zero for at least 2 of the 3 seeds, and the correct stops, stuck events and blocking are
not worse; against round 6 of the same seed, reported. The development set's 60 only
then.

## Note of 2026-12-28: round 7's result

Round 7 (2,844,384 examples): the 18 seeds again on S1 to S6 (108 episodes) and 11 new
seeds of 60 screened (115). One runner's 11 episodes ran past their end until the
timeout, its cause not known (logs overwritten by the reruns); they ran again and the
first tries were not trained on.

On the 22, reversals a minute (mean) against the floor and shuffle student of the same
seed:

| Seed | Before | Round 7 | Difference | Correct stops |
|---|---|---|---|---|
| 0 | 27.35 | 11.93 | -15.43 (-21.27, -10.00) | 9 -> 5 of 11 |
| 1 | 24.14 | 8.75 | -15.39 (-18.79, -11.86) | 10 -> 10 |
| 2 | 22.69 | 11.32 | -11.37 (-14.66, -8.16) | 10 -> 6 |

The reversals fell for all three seeds; for round 6 they had for one. But the correct
stops fell for seeds 0 and 2 (all lost in S2 and S5), and blocking rose from 0 to 2 for
both: **the criterion fails**. Seed 1 alone meets it. The baseline on the 22: 4.5 a
minute (median), 11 of 11 stops.

The steering on the student's own states improves round by round, as DAgger should; what
the stops lose is looked at next, before any choice of what follows.
