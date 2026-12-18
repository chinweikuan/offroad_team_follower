# 0021. Relative thresholds: margins for non-inferiority

Status: Accepted
Date: 2026-12-13

## Context

The acceptance (requirements, section 5.3) asks that no relative metric be worse than
the baseline within its confidence interval, and that one or two be clearly better.
Four relative metrics had their thresholds "set after first measurements": terrain and
people interventions, RMS jerk and steering reversals; the others said "no worse than
baseline". The intervals are those of `compare_methods` (ADR 0013, note of 2026-12-13):
the difference of a method from the baseline, paired by scenario and seed, by a
bootstrap within each scenario.

The first measurements are the phase 2.f batch, S1 to S7 x 10 seeds with RPP:

| Metric | Baseline | Interval half-width, 70 pairs |
|---|---|---|
| In range | 0.83 | 0.03 |
| Someone behind | 0.92 | 0.03 |
| Correct stops | 0.73, of 26 | 0.09 |
| Terrain interventions per run | 0.057 | 0.065 |
| People interventions per run | 0.014 | 0.02 |
| Blocking episodes per run | 0.057 | 0.05 |
| Stuck events per run | 0 | 0 |
| RMS jerk | 0.648 m/s³ | 0.04 |
| Steering reversals per minute | 4.12 | 0.2 |

## Options and decisions

### What "worse within its confidence interval" means

- **A. Worse only when the whole interval is on the worse side.** No number to choose,
  but the wider the interval, the easier it passes: a method with more variance, or
  fewer runs, is less often found worse. Terrain interventions, at [-0.029, +0.100],
  could hardly be found worse at all.
- **B. Non-inferiority: the worse end of the interval stays within a margin.** Each
  relative metric needs a margin, the smallest difference that matters. An interval too
  wide to tell fails, which is what the requirements ask for: add runs (section 6).
- **C. The mean difference is no worse; the interval is only reported.** Does not use
  the interval, which section 5.3 asks for.

**B.** A rewards a method for being unsteady. The margins are the thresholds that were
to be set after the first measurements.

### The form of the margins

- **A. A fraction of the baseline for every metric.** The same for all, but a fraction
  of almost nothing is nothing: 10 % of 0.057 terrain interventions per run is 0.006, a
  tenth of the interval, and 10 % of no stuck events is none.
- **B. By the kind of metric.** Fractions and continuous metrics by a difference that
  would be noticed; rare events by a number of events more per run, such as one more
  in ten runs.
- **C. From the spread**, such as half the baseline's standard deviation between seeds.
  It measures the noise, not what matters, and for metrics that are almost always 0 it
  is almost 0.

**B.** Each number has a stated reason, and "one more in ten runs" tells at once how
many runs it takes to find.

### The margins

| Metric | Better | Margin | Why |
|---|---|---|---|
| In range | Higher | 5 points | One point is about 2.2 s per run; 5 points, 11 s, is a bend of the trail or one stop of the leader, a lapse the team would notice. 2 points would need about 25 runs per scenario |
| Someone behind | Higher | 5 points | One point is about 2.4 s per run; the same reasoning |
| Correct stops | Higher | 10 points | One more wrong stop in ten, which the team sees at once. One stop is about 4 points of the 26; 5 points would need three to four times the stops. If the interval is too wide, more S2 runs, where the leader stops, are cheaper than more of all |
| Terrain interventions per run | Lower | 0.1 | One more in ten runs; the filter brakes, no harm done |
| Blocking episodes per run | Lower | 0.1 | One more in ten runs; a social lapse |
| People interventions per run | Lower | 0.05 | One more in twenty runs: the method came too close to someone and the filter had to stop it. With 70 runs, one more is within the margin and two more beyond |
| Stuck events per run | Lower | 0.05 | One more in twenty runs; stuck for 30 s ends the run as a failure |
| RMS jerk | Lower | 10 % of the baseline | As strict as the fractions (5 points of 0.83 is 6 %); 5 % is within the interval |
| Steering reversals per minute | Lower | 10 % of the baseline | The same |

The thresholds count events, not their time: `terrain_intervention_s`,
`people_intervention_s`, `blocking_s` and `stuck_s` are reported, not judged, so that
one lapse is not judged twice.

### Clearly better

- **A. The whole interval on the better side**, not including 0. More runs narrow the
  interval, until any improvement, however small, is clear.
- **B. The whole interval beyond the margin on the better side.** The margin is the
  smallest difference that matters, both ways: within it a method is not worse, and
  beyond it, on the better side, it is clearly better.
- **C. The mean beyond the margin and the interval not including 0.** Between the two,
  with two conditions to explain.

**B.**

## Decision

A relative metric is **worse than the baseline** when the worse end of its interval is
beyond its margin on the worse side, and **clearly better** when the whole interval is
beyond its margin on the better side; the margins are those above. `compare_methods`
gives the margin and both judgments for every relative metric, and the acceptance's
relative part over all scenarios.

## Consequences

- **The margins are judgment, not measurement**, as are the absolute thresholds (0.5 m,
  1.5 m, 60 degrees). That is how non-inferiority margins are set: what difference
  matters is a question of the application, and statistics does not answer it. What
  keeps them honest:
  - they are set before the measured method's results: the student's (phase 3) are not
    there yet. **The teacher's were**: this batch was looked at before the margins were
    set. The margins were reasoned from the baseline and from what a team would notice,
    not from the teacher's results, and "clearly better" was chosen before the teacher
    was judged by it; still, a reader should know;
  - each has its reason above;
  - the intervals are reported in full, so a reader can apply other margins;
  - every conclusion is also judged at half and one and a half times the margins
    (`worse_x0.5`, `better_x1.5` and so on); a conclusion that holds only at one margin
    is said to.
- **The teacher against the baseline**, on the batch above: worse in none; clearly
  better in RMS jerk (-0.162 [-0.203, -0.129], margin 0.065) and steering reversals
  (-3.89 [-4.08, -3.71] per minute, margin 0.41). Its terrain interventions are at the
  edge: +0.029 [-0.029, +0.100], the worse end exactly at the margin of 0.1; at half
  the margin they are worse. In range (+0.040 [+0.014, +0.073]) and someone behind are
  better, but not clearly: the interval reaches below 5 points.
- The baseline's smoothness comes mostly from the noise of its inputs (ADR 0011): the
  teacher, the same program on true inputs, reverses 0.23 times a minute. "No worse
  than the baseline" is a low bar there; smoothness is more likely to show as clearly
  better (section 5.3) than to fail.
- No outside reference was found for how much jerk a team walking beside a ground
  robot would notice; ride-comfort studies concern passengers. The 10 % rests on being
  as strict as the other relative metrics.
- Rare events need many runs: with 70, terrain interventions' interval is about as wide
  as their margin. A method with a few more is found worse only at the edge; more runs
  narrow it.
- The margins are per run and pooled over S1 to S7. The per-scenario judgments only show
  where a difference comes from; with 10 pairs they are wide.

## Note (2026-12-18): the margins checked in lockstep

The phase 2.f batch was run again in lockstep (ADR 0024), the same S1 to S7 x 10 seeds
with RPP, 70 pairs, and both batches compared with `compare_methods` as it is now:

| Metric | Baseline, before | Lockstep | Half-width, before | Lockstep | Margin |
|---|---|---|---|---|---|
| In range | 0.830 | 0.853 | 0.029 | 0.019 | 5 points |
| Someone behind | 0.918 | 0.945 | 0.029 | 0.023 | 5 points |
| Correct stops, of 26 | 0.731 | 0.769 | 0.089 | 0.050 | 10 points |
| Terrain interventions per run | 0.057 | 0 | 0.064 | 0 | 0.1 |
| People interventions per run | 0.014 | 0 | 0.021 | 0 | 0.05 |
| Blocking episodes per run | 0.057 | 0.071 | 0.050 | 0.050 | 0.1 |
| Stuck events per run | 0 | 0 | 0 | 0 | 0.05 |
| RMS jerk | 0.648 m/s³ | 0.414 m/s³ | 0.037 | 0.022 | 0.065, now 0.041 |
| Steering reversals per minute | 4.12 | 3.97 | 0.18 | 0.21 | 0.41, now 0.40 |

**The margins are unchanged.** Every interval is narrower than its margin, so no
metric needs more runs to be judged. The margins of RMS jerk and steering reversals
are 10 % of the baseline and follow it; jerk's is now stricter, 0.041.

- **The baseline is better in lockstep**: in range +2 points, someone behind +3, RMS
  jerk 36 % lower. The teacher against it: worse in none; clearly better in RMS jerk
  (-0.178 [-0.201, -0.156]) and steering reversals (-3.79 [-4.00, -3.58] per minute),
  at half, one and one and a half times the margins. Its lead shrank: in range +0.020
  [+0.003, +0.040], someone behind +0.008 [-0.014, +0.031], no longer better. Its
  terrain interventions, at the edge before, were none.
- **Neither had a terrain or people intervention**, and neither was stuck. With the
  baseline at 0 the difference is the method's own count, and its interval has no
  baseline's spread: the margin then acts as a limit on the method. With one event in
  each run that has any, a method is found worse at 4 terrain interventions in 70 runs
  spread over the scenarios, or 5 in one scenario, and at 2 people interventions or 2
  stuck events (`compare` on these counts; the bootstrap's interval reaches beyond the
  mean). The margin table's "one more is within the margin and two more beyond" holds.
  These are stricter than with the batch before, whose baseline had 4 terrain
  interventions; the reasons for the margins are about what the team would notice, not
  about the baseline's count, so they stay.
