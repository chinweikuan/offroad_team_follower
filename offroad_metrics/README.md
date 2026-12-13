# offroad_metrics

The metrics of the requirements (section 5.2), computed offline from recorded episodes
(ADR 0013) in plain Python, without ROS. What each one means in detail, and why, is in
[ADR 0017](../docs/adr/0017-metric-definitions.md).

```bash
ros2 run offroad_metrics compute_metrics /root/ws/runs/test --out metrics.csv
```

The directory is what `run_episodes` (offroad_episode) writes. Every episode gets one
row: its scenario, seed, method and commit, how it ended, `status` (`ok`, or `not_saved`
when the recording is missing), the time the rows cover after the warm-up
(`duration_s`), gaps between rows over 0.5 s (`gaps`), and the metrics.

| Part | Use |
|---|---|
| `episode.py` | Reads an episode: rows after the warm-up, positions along the trail |
| `task.py` | Task metrics |
| `safety.py` | Safety metrics, with the safety filter's body-to-body distance (offroad_safety) |
| `social.py` | Social metrics |
| `terrain.py` | Terrain metrics |
| `smoothness.py` | Smoothness metrics, from the true motion |
| `compute.py` | `compute_metrics`: one row per episode, as CSV |
| `compare.py` | `compare_methods`: a method against the baseline, with confidence intervals |
| `absolute.py` | `check_absolute`: a method's absolute thresholds in every run |

A method is compared with the baseline from their two tables:

```bash
ros2 run offroad_metrics compare_methods baseline.csv method.csv --out compare.csv
```

Episodes are paired by scenario and seed, as the team follows the same script in both.
For each metric it gives the baseline's and the method's value, their difference (method
minus baseline) and its 95 % interval: a percentile bootstrap of 10 000 resamples that
draws each scenario's pairs from its own. One row per metric over all scenarios
(`scenario` is `all`), then over each scenario; without `--out` only the first are
printed. A rate is its totals: correct stops over evaluated stops. Why, in ADR 0013 (note
of 2026-12-13).

Each relative metric of the requirements has a margin (ADR 0021): `margin`, in the
metric's units; `worse` when the worse end of the interval is beyond it on the worse
side; `clearly_better` when the whole interval is beyond it on the better side; and the
same at half and one and a half times the margins (`worse_x0.5`, `better_x1.5`, ...).
The last lines give the acceptance's relative part over all scenarios: the metrics worse
than the baseline and those clearly better (to standard error without `--out`).

A method's absolute thresholds are checked from its table alone:

```bash
ros2 run offroad_metrics check_absolute method.csv
```

Every run must meet them: robot-caused minimum distance at least 0.5 m (a run where the
robot approached no one meets it), robot-caused close time at most 5 s, no pass between
and no tip-over. Per scenario and threshold it gives the runs, those that fail and their
seeds, and the worst value; then the close time over the runs without people
interventions, reported, not judged; and last, whether every run met them (ADR 0017,
note of 2026-12-13).

## Metrics

| Area | Column | Meaning |
|---|---|---|
| Task | `same_direction_s` | s of same-direction travel: the leader walking |
| Task | `in_range_fraction` | Fraction of it 10 to 20 m from the leader, along the trail |
| Task | `someone_behind_fraction` | Fraction of the time with someone behind the robot along the trail, resting people included, leaving out the time after a scripted overtake left nobody behind until someone is again (ADR 0017) |
| Task | `someone_behind_any`, `someone_behind_excused_s` | The same fraction over all the time; the s left out |
| Task | `stops_total`, `stops_evaluated`, `stops_correct`, `correct_stop_rate` | The leader's stops; those still going at their deadline; those where the robot had stopped within 20 m by then |
| Safety | `min_gap`, `min_robot_caused_gap` | m, body to body: the smallest to anyone; the smallest while the robot approached them: closed in by 5 cm over the last 1 s |
| Safety | `robot_caused_close_s` | s within 1.5 m of someone, from when the robot has closed in on them by 5 cm in each such stretch, counted from 1 s before it |
| Safety | `terrain_interventions`, `terrain_intervention_s` | Stretches the filter slowed or stopped for terrain, merged within 1 s; their total time |
| Safety | `people_interventions`, `people_intervention_s` | The same for people |
| Social | `passes_between` | The whole robot crossing, by its own move, the line between two people closer than 3 m, between them |
| Social | `blocking_events`, `blocking_s` | Stretches, merged within 1 s, longer than 3 s, in which the robot is in the way of someone it should make way for (a member heading toward the leader, or the leader walking on; both predicted 3 s ahead); the time blocking anyone |
| Terrain | `tipped`, `max_tilt_deg` | Tilted more than 60 degrees; the largest tilt |
| Terrain | `stuck_events`, `stuck_s` | The leader walking more than 20 m ahead for 10 s while the robot stayed within 0.1 m; stretches merged within 1 s; the time stuck |
| Smoothness | `rms_jerk` | m/s³, the second derivative of the true linear velocity |
| Smoothness | `steering_reversals`, `reversals_per_min` | The true angular velocity going from above 0.1 rad/s to below -0.1 or back |

A failed episode's metrics cover the time until it failed. Fractions and rates are empty
when there is nothing to measure, such as no stop to evaluate.

## Tests

- `test/test_task.py`: each task metric on small hand-made episodes, including the edges
  of the range, a gap between rows, resting members and the leader behind the robot, a
  far robot closing in before its deadline, and stops that are not evaluated; reading a
  recording and a missing one.
- `test/test_safety.py`: distances with the robot's heading; a robot driving up to
  someone and a person walking up to the robot; time close counted from the robot's
  approach within a stretch, and once for two people; one row of rolling back or of
  turning in place, a member catching up with a robot driving away, a robot stopping
  just within 1.5 m, creeping closer, and someone walking closer to a robot that
  stopped; interventions merged within 1 s.
- `test/test_social.py`: driving between two people, apart or outside them, in single
  file between them, someone walking past a standing robot, cutting across between two
  walking; standing in someone's way, a member heading toward the leader or not, a leader
  walking back to a waiting robot, walking ahead at the same speed, behind them,
  blocking that flickers, and blocking too short to count.
- `test/test_smoothness.py`: jerk of constant acceleration and of a cubic speed profile,
  not across a gap; reversals beyond the threshold, noise around zero, per minute.
- `test/test_absolute.py`: every threshold met, at its edges and just beyond, one pass
  between and one tip-over, a robot that approached no one, one run failing its
  scenario, an episode not saved, and close time over the runs without people
  interventions.
- `test/test_compare.py`: the same episodes differ by nothing; a shift in every pair is
  its interval exactly, whatever the spread between seeds; resampling within each
  scenario; one scenario with a difference; episodes that do not pair or were not saved;
  an empty metric; a rate of totals, not a mean of rates; booleans; the same interval
  each time. Judging: a fraction, events and a margin of the baseline at their margins,
  an interval across zero, half and one and a half margins, every relative metric with
  a threshold, and the acceptance's lines.
- `test/test_terrain.py`: tipping at 60 degrees; stuck after 10 s behind a walking leader,
  not when close, the leader not walking, creeping, or the situation broken; getting
  stuck twice.
