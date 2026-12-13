# 0017. Metric definitions as implemented

Status: Accepted
Date: 2026-12-09

## Context

The requirements (section 5.2) define the metrics in a sentence each, and ADR 0013
decided that they are computed offline from the recorded episodes, by a module without
ROS. Implementing them meets questions the sentences leave open: what counts as the
leader stopping, which distance to the leader, what happens with an episode that failed
early. This record keeps the answers. It grows with the metrics, one category at a time
(phase 1d): task, safety, social, terrain, smoothness.

The module is `offroad_metrics`. It reads the runner's `.json` and the recorder's
`.npz` of each episode and writes one row per episode.

## Options and decisions

### Every episode

- **Rows.** Rows after the warm-up (ADR 0013) count. Each stands for the time to the
  next row, at most 0.5 s: rows come every 0.1 to 0.2 s, and during a longer gap nothing
  is known, so it counts for no metric. The number of such gaps is reported per episode.
  Since Fast DDS runs over UDP only (ADR 0013, note of 2026-12-09), none occurred in 55
  episodes.
- **Positions along the trail.** Everyone is projected onto the trail's center line; s
  is the distance along it.
- **Failed episodes** (tipped over, stuck for good, left the map) get their metrics
  over the time until they failed, with the end, the failure flag and the duration in
  the same row. Options were to give them the worst value of each metric, which mixes
  failing with doing badly so the two cannot be told apart later, or to leave them out,
  which favors a method that fails in the hard situations (survivor bias): a method that
  tips over early can score well on the time it lasted. **The table records; how
  failures enter the comparison is decided when the results are combined (phase 4), and
  that decision has to deal with this bias.**
- **Episodes not saved** (the runner's timeout, not the method's doing) keep a row
  marked `not_saved` with empty metrics. They count for nothing and are run again with
  the same seed.

### Task

**Same-direction travel is the leader walking**, as the team script records the state
(ADR 0013). Stopped, waiting for the last member, and backtracking are not. The state
changes when the script decides, not when the speed reaches zero: for about a second
while the leader brakes or turns, the label runs ahead of the motion. A speed threshold
would remove that, but it is the kind of inferred edge ADR 0013 chose the recorded state
to avoid, and the second is the same for every method.

**The distance to the leader is along the trail**: the leader's s minus the robot's.
The straight-line distance is what the robot's beacon measures (ADR 0006), but the rule
of 10 to 20 m is about the team's spacing, and on a bend the straight line can be in
range while the team is strung out far longer. The metrics measure the task from ground
truth (requirements, section 5.1); how to keep the distance with what the robot senses
is up to each method, which can follow the leader's track. On Weasel Trail the two hardly
differ: 20 m along the trail is at least 19.3 m in a straight line. Unseen terrain (S8)
may bend more.

**Someone behind the robot** orders everyone by s, resting people included. A robot
ahead of the leader has the leader behind it; that robot is out of range anyway. Time
after a scripted overtake left nobody behind is excused (note of 2026-12-11).

**A leader's stop** is a stretch in which the leader is stopped or waiting for the last
member: what the robot should do does not depend on why the leader stopped (rule 4.2).
S2's stops last 24 to 29 s and the waits in S5 and S6 13 to 73 s. A stop that began
before the end of the warm-up is not evaluated, nor one that ends, or whose episode
ends, before its deadline, such as the stop at the route's end, after which the episode
ends at once.

**The deadline is 5 s after the stop, plus the time to close the distance beyond 20 m at
the robot's top speed of 1 m/s.** By then the robot has to move slower than 0.05 m/s,
within 20 m of the leader along the trail. Rule 4.2 asks a robot farther than 20 m to
close to 20 m and then stop, which 5 s cannot allow from 25 m; a fixed 5 s would fail a
robot that follows the rule, and count again what the 10 to 20 m metric counts already.
Leaving far stops out would not measure the closing at all. The cost: a robot far behind
gets more time, so fewer of its stops may be evaluated; the table reports the stops
evaluated and all stops. The robot's true speed when standing was 0.0000 m/s in the
recordings, so the 0.05 m/s threshold has margin.

| Metric | Column |
|---|---|
| Same-direction travel 10 to 20 m from the leader | `in_range_fraction`, over `same_direction_s` |
| At least one person behind the robot | `someone_behind_fraction` |
| Correct stops | `correct_stop_rate`: `stops_correct` of `stops_evaluated`, of `stops_total` |

### Safety

**Distances to people use the safety filter's own function** (offroad_safety,
`body_gap`): from the robot's footprint of 0.7 x 0.52 m, turned to its recorded heading,
to the surface of the person's cylinder. The metrics and the filter measure the same
thing. Everyone counts, the leader included.

**The robot approaches someone** in a row when, with that person held where they were in
the row before, the robot's own move since then shrank the distance faster than
0.05 m/s (requirements, note 1). The minimum distance is over the rows where the robot
approaches that person.

**Time closer than 1.5 m counts a stretch within 1.5 m of someone from the first row in
which the robot approached them to the stretch's end.** Counting row by row would leave
out a robot that drives up to someone and stands there, which is what the metric is
about. Counting a stretch only when the robot approached in its first row, as first
decided, missed the `trail` method following a member within 1.5 m for 240 s
(S2, seed 100004): they came within 1.5 m in the first row after the warm-up with both
nearly standing, and the robot then closed in in 2173 of the rows. From the first
approach on, a robot that drives up and stands counts, a person who walks up to a robot
that does not move does not, and a robot that closes in on someone who came up to it
counts from then. A row counts once however many people are close.

**Interventions are stretches of rows with the cause, merged when at most 1.0 s apart**,
the filter's prediction horizon (ADR 0014): let go for less than that, it is still the
same situation. Unmerged, people interventions flicker as the filter slows, lets go and
slows again behind someone: over 35 `trail` episodes, 2096 stretches unmerged, 535
merged within 0.5 s, 239 within 1 s and 116 within 2 s; terrain interventions were 28
however merged. The count still depends on the merging, so the total time with each
cause is reported too, which does not.

| Metric | Column |
|---|---|
| Minimum distance, robot-caused | `min_robot_caused_gap`; `min_gap` over everything, for reference |
| Time closer than 1.5 m, robot-caused | `robot_caused_close_s`; runs without people interventions are those with `people_interventions` 0 |
| Terrain interventions | `terrain_interventions`, `terrain_intervention_s` |
| People interventions | `people_interventions`, `people_intervention_s` |

### Social

Everyone is a team member here, the leader included: rule 4.2 forbids blocking anyone's
path.

**Passing between two people closer than 3 m: the robot's whole footprint goes from one
side of the line through them to the other, crossing it between them, by its own
move.** With the two held where they were when the robot was last wholly on one side, it
has to end wholly on the other, so a person walking past a standing robot, which sweeps
their line over it, does not count. Over 35 `trail` episodes, the robot's center never
crossed such a line, but its footprint touched one 12 times: each time the two were
2.8 to 3.0 m apart in single file with the robot between them, which is the middle of
the team the rules ask for, or one walked past the standing robot. Counting the
footprint touching the line would have failed the absolute threshold of 0 for walking in
line; counting the center crossing it could count a robot in single file that sways
across the line.

**Blocking counts only where rule 4.2 asks the robot to make way**: for a member heading
toward the leader (moving within 45 degrees of the direction to the leader, rule 4.3)
and for the leader walking on. The rules ask the robot to wait for a leader walking back,
and allow it to stop and let a member not heading toward the leader walk around it, so
these are not blocking. Counting everyone, 3 of the 4 blocking events of the `trail`
method in S3 were the leader walking back to the robot standing still, as the rule asks,
and passing it 1 m to its side; with the rule's cases, 1 remained, a member heading
toward the leader.

**Blocking: the person moving faster than 0.1 m/s, the robot ahead of them along their
direction of motion, both predicted at constant velocity for 3 s, come within 1 m of each
other, body to body, and closer than now by more than 0.05 m.** Velocities are
differences of positions 0.5 s apart. The requirements' "within 1 m of the predicted
path" taken with the robot where it is counted the last member walking behind the robot
at nearly its speed as blocked for 192 s (S1, seed 100001), and anyone within
1 m behind the robot as blocked too; that is walking in single file, or being close,
which the safety metrics measure. Predicting both, the distance of people walking in
single file at the same speed does not shrink, however close; a robot standing or slower
in someone's way does. The center distance instead of body to body would need the two
nearly touching (0 events in 35 episodes).

**Stretches of blocking someone are merged when at most 1 s apart, as interventions
are, and a merged stretch longer than 3 s counts once.** A member walking behind the
robot speeds up and falls back as it keeps its own gap, so the blocking flickers: in S1,
seed 100001, 194 stretches of 0.1 to 0.4 s over 40 s, none longer than 3 s. Over the 35
episodes, unmerged stretches gave 3 events, merged within 0.5 or 1 s 39, within 2 s 28.
The total time of blocking is reported too.

| Metric | Column |
|---|---|
| Passes between two people closer than 3 m | `passes_between` |
| Blocking longer than 3 s | `blocking_events`; `blocking_s`, the time blocking anyone |

### Terrain

**Tipping over is a tilt over 60 degrees**, the angle between the body's up axis and the
vertical, as the episode's end (ADR 0013). A tipped episode ends there, so it counts at
most once; the largest tilt is reported too.

**Stuck: the leader walking and more than 20 m ahead along the trail has held for 10 s,
and the robot has stayed within 0.1 m of where it was then all along.** It is the
episode's stuck end (offroad_episode, `ending.py`) with the metric's 10 s and 0.1 m
instead of 30 s and 0.5 m. Stretches stuck are merged within 1 s, as interventions, and
each counts once; the time stuck is reported too. Over the 35 `trail` episodes, 4 of the
5 S6 episodes had one: the safety filter held the robot 0.6 m behind the member resting
ahead of it while the leader walked on 25 m ahead.

| Metric | Column |
|---|---|
| Tip-overs | `tipped`; `max_tilt_deg` |
| Stuck events | `stuck_events`; `stuck_s` |

### Smoothness

**Both come from the robot's true motion**, not the commands, as all metrics come from
ground truth (requirements, section 5.1): what the robot did, with the acceleration
limit, the filter and the terrain in it. A command jumping from 0 to 0.6 m/s is a burst
of jerk in the commands but not in the motion, which the acceleration limit smooths.

- **RMS jerk** is the second derivative of the true linear velocity by finite
  differences over the rows, never across a gap between them, weighted by the time each
  row stands for. Its noise: with the command steady at 0.6 m/s, the true speed varied
  by 0.003 m/s (standard deviation), about 0.3 m/s³ of jerk at rows 0.1 s apart. A
  standing robot measured at most 0.03 m/s³; a moving one at least 0.25. ADR 0013 checks
  the noise on the baseline in phase 2 and adds a low-pass filter if it dominates.
- **Steering reversals** are changes of the true angular velocity from above 0.1 rad/s
  to below -0.1 or back; within 0.1 it keeps the last side. With a steady command the
  true angular velocity varied by 0.019 rad/s, well within the threshold. None of the
  methods run so far steers back and forth, so only the unit tests check the count.

| Metric | Column |
|---|---|
| RMS jerk | `rms_jerk` (m/s³) |
| Steering reversals per minute | `reversals_per_min`; `steering_reversals` |

### All metrics on recorded episodes

Over S1 to S7 with seeds 100001 to 100005, 35 episodes per method, every episode saved
and without gaps:

| Median [min, max] | `none` (stands) | `forward` (drives straight) | `trail` (the trail's center line) |
|---|---|---|---|
| End | stuck: 35 | tipped: 35 | time: 31, route: 4 |
| In range | 0.32 | 0.91 | 0.65 |
| Someone behind | 0.19 | 0.45 | 0.71 |
| Correct stops | none evaluated | 0 of 1 | 6 of 12 |
| Robot-caused minimum | never approached | 1.66 m | 0.57 m [0.47, 1.53] |
| Robot-caused time within 1.5 m | 0 | 0 s | 172 s |
| People interventions | 0 | 0 | 3 [0, 28] |
| Passes between two | 0 | 0 | 0 |
| Blocking events | 0 [0, 1] | 1 [0, 2] | 0 [0, 12] |
| Largest tilt | 14.6° | 101.7° | 29.7° |
| RMS jerk | 0.00 | 0.66 | 1.60 m/s³ |
| Steering reversals | 0 | 0 | 0 |

The values match what each method does. `forward` tipped over in all 35 at the strip's
edge: the terrain is 40 m wide, and driving straight the robot left it at y = -19.7 m,
its front wheels off the ground, before the episode's end for leaving the map, which
looks at the robot's center, could hold. The filter let it go, as unseen ground is free
(ADR 0007).

## Consequences

- The definitions here are what the metrics mean; the requirements point to this record.
- The baseline (ADR 0011) keeps 10 to 20 m with the beacon's straight-line range. On
  Weasel Trail that is within 0.7 m of the distance along the trail; if S8's trail bends
  more, the baseline may need to measure along the leader's track (phase 2).
- Phase 4 decides how failed episodes and unevaluated stops enter the comparison.
- In 9 of the 35 `trail` episodes the robot-caused minimum was 0.47 to 0.49 m, under
  the absolute threshold of 0.5 m. It was first put down to braking; it was not. In
  every case a member was passing the robot 1.0 m to its side between centers, the
  team script's distance (ADR 0012), 0.49 m body to body, and the robot driving on
  brought its front corner 2 to 3 cm closer. People now pass the robot 1.1 m to its
  side, 0.59 m body to body (ADR 0012, note of 2026-12-09): over the same 35 episodes
  the robot-caused minimum was at least 0.57 m.
- The episode's ends were aligned with these findings (ADR 0013, note of 2026-12-09):
  leaving the map holds 1 m before the terrain's edge, and the stuck end measures the
  leader's distance along the trail, as the metrics do.
- The terrain the episodes ran on is given to the module (`--terrain`); the runner does
  not record it yet. S8 needs it recorded.

## Note (2026-12-11)

Two definitions changed after phase 2.c's episodes with the rule program (ADR 0018).

**Someone behind: scripted overtakes are excused.** In S4 and S7 the only member behind
the robot overtakes it, as the scenario has them do; afterwards nobody is behind for the
rest of the episode, about 70 % of S4's time, unless the robot passes people walking
ahead, which it does not (ADR 0018, note of 2026-12-11). Counting that against the robot
would score the scenario, not the robot, and a looser team in the field may well leave a
robot at the back for reasons of its own. But being passed is not always beyond the
robot: one too slow is caught up on and passed by members walking normally, as MPPI was
(someone behind 0.27 against RPP's 0.76). So, as the safety metrics count only the
approaches the robot caused, time with nobody behind is excused from the moment the last
people behind the robot passed it while overtaking (state OVERTAKING, set only by the
scenario) until someone is behind it again. Being passed by someone walking, or backing
past someone, still counts. `someone_behind_any` keeps the fraction over all the time,
and `someone_behind_excused_s` the time left out, so that a good fraction over little
time shows. The requirements now also say why someone behind is wanted: someone sees the
robot and its load.

**Blocking: velocities over 1 s.** In every scenario with seed 100003 the robot blocked
the same member 7 to 11 times an episode, up to 32 s. The member walked 2.0 m behind it
(standard deviation 0.09 m) at its own gap to the person ahead and its mean speed, never
held up, but drifting sideways: over 0.5 s their speed read up to 0.2 m/s above the
robot's, enough to predict them within 1 m in 3 s. Over the 21 episodes of the last RPP
batch, blocking events per episode were:

| Velocity window | 0.5 s | 1.0 s | 1.5 s | 0.5 s, SHRINK 0.3 m | 1.0 s, SHRINK 0.3 m |
|---|---|---|---|---|---|
| Events (s) per episode | 2.57 (8.7) | 0.24 (2.5) | 0.24 (2.1) | 2.48 (7.6) | 0 (1.2) |
| S1, seed 100003 | 10 (31.7) | 0 (2.2) | 0 (1.3) | 10 (31.7) | 0 (2.2) |
| S7, seed 100003 | 6 (26.2) | 5 (21.5) | 5 (20.3) | 6 (12.7) | 0 (2.0) |

A 1 s window removes the false events and keeps S7's, two members overtaking at once,
which recur in every run; a larger SHRINK misses the cause and removes those too. The
rule program estimates velocities the same way (`offroad_follower.tracks`), so what it
avoids is what is measured; it notices someone speeding up about 0.5 s later.


## Note (2026-12-13): approaches over 1 s, not in one row

A robot-caused approach was one row in which the robot's own move closed on someone
faster than 0.05 m/s, and one such row made a whole stretch within 1.5 m count. In the
phase 2.e comparison (ADR 0018, note of 2026-12-13), 63 episodes of the teacher, the
rules and the baseline, five stretches counted, 1.6 to 17.8 s long. Each had a single
such row: the robot rolling back on a slope or starting (0.066 to 0.092 m/s), or turning
0.03 rad in place, its corner swinging toward a member behind it (0.053 m/s). Over each
stretch the robot moved away from that person, by 0.28 to 10 m; the most it closed in
was 1.3 cm. Over all 5606 stretches within 1.5 m in those episodes, the robot itself
never closed in by more than 1.3 cm. With skid steering such rows were as common, up to
0.22 m/s, 2.2 cm in a row (ADR 0020).

Three options: a distance the robot must close in, a number of rows in a row, or a
higher speed. A speed above the noise, 0.25 m/s, would miss a robot creeping closer; a
count of rows starts again at any pause. **The robot approaches someone when it has
closed in on them by 5 cm or more over the last 1 s**, net: moving back counts against,
so going back and forth cancels out. 5 cm is the filter's closing speed over its horizon
(0.05 m/s for 1 s, ADR 0014), more than twice the largest noise seen.

- **Time closer than 1.5 m** counts a stretch from the row at which the robot has closed
  in on that person by 5 cm, summed from 1 s before the stretch began. A robot that
  drives up and stops just within 1.5 m counts from the stretch's first row; a member
  who comes up to a robot standing or driving away never counts.
- **The minimum distance** is over the rows where the robot approaches that person, as
  above: once it stands, someone walking closer is not the robot's doing. For 1 s after
  the robot stops, its last 5 cm still count.

On the same 63 episodes, robot-caused close time fell to 0 in all (it was 0.80 s for the
teacher, 0.67 s for the baseline, from 1 and 4 episodes), and the lowest robot-caused
minimum rose from 1.12 to 1.67 m; nothing else changed. The `trail` episodes above, whose
corner came 2 to 3 cm closer to members passing beside it, were measured with the old
definition.

## Note (2026-12-13): the close-time threshold, and absolute thresholds per run

**5 s of robot-caused close time per run stays, no longer provisional.** It was set in
the first draft of the requirements without a stated reason, to be reviewed after the
first measurements. The reason now: safety is the minimum distance's, 0.5 m, enforced
by the filter (ADR 0014); 1.5 m is the distance at which the team is comfortable, where
a short lapse can be borne. Close time counts from the robot's 5 cm approach to the end
of the stretch within 1.5 m, so one lapse lasts as long as the encounter. Over the 140
episodes of phase 2.f (S1 to S7 x 10 seeds, the baseline and the teacher with RPP), of
7359 stretches within 1.5 m, by anyone's doing:

| | Baseline | Teacher |
|---|---|---|
| Stretches per run | 46 | 59 |
| Length, median / 95th percentile | 0.2 / 2.8 s | 0.2 / 1.6 s |
| Those within 1.3 m, median / 90th percentile | 4.4 / 10.6 s | 4.4 / 11.5 s |
| Longest | 25.0 s | 36.5 s |

Most are people passing the robot at the edge of 1.5 m. Those that come closer last
4.4 s at the median: one lapse in a typical close encounter is within 5 s. One in a long
encounter, over 10 s in about one in ten, is not, as the robot then stayed close. None of
the 7359 counted as robot-caused; the robot-caused minimum was at least 1.61 m. 0 s would
fail a run for one 5 cm drift, which a learned policy may well have; 1 or 2 s would
have no better reason than 5.

**Every run meets every absolute threshold** (requirements, section 5.3, "in every
scenario"): the minimum distance, the close time, passes between and tip-overs are per
run, and one close call is not made up for by nine runs far away, as an average would.
A run in which the robot approached no one has no robot-caused minimum and meets it.
`check_absolute` (offroad_metrics) checks a method's table so; both the baseline and the
teacher met all four in all 70 runs.
