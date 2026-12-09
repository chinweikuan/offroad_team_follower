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
ahead of the leader has the leader behind it; that robot is out of range anyway.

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

## Consequences

- The definitions here are what the metrics mean; the requirements point to this record.
- The baseline (ADR 0011) keeps 10 to 20 m with the beacon's straight-line range. On
  Weasel Trail that is within 0.7 m of the distance along the trail; if S8's trail bends
  more, the baseline may need to measure along the leader's track (phase 2).
- Phase 4 decides how failed episodes and unevaluated stops enter the comparison.
- The terrain the episodes ran on is given to the module (`--terrain`); the runner does
  not record it yet. S8 needs it recorded.
