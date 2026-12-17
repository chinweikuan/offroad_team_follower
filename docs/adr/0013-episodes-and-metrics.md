# 0013. Episodes and metrics: a fresh start per episode, metrics computed offline

Status: Accepted
Date: 2026-12-06

## Context

The comparison takes 320 evaluation episodes (requirements, section 6), and behavior
cloning with DAgger needs several hundred more to collect data. An episode lasts 4
minutes of simulated time. The recorder (offroad_observation) saves one `.npz` per run,
with a row every 0.1 s: the observation, the command, the robot's true pose and
velocity, and every person's true position.

The metrics (section 5.2) are computed from ground truth sampled every 0.1 s. Some need
more than positions: same-direction travel and the correct-stop rate depend on what the
leader is doing, and the stuck metric depends on "the robot not being in a stop-and-wait
state", a state of the rule program that a learned policy does not have.

Three questions are decided here: how an episode starts and ends, how the simulation is
reset between episodes, and how the metrics are computed.

## Options

### Reset between episodes

**A. Restart everything.** Stop Gazebo and every node, and launch again. Each episode
starts from a clean state.

**B. Reset in place.** Keep Gazebo running; move the robot back, clear the terrain map,
the costmaps and Nav2, and restart the team script. Faster, but every node that keeps
state must be reset correctly. One that is missed, such as a costmap keeping an obstacle
from the last episode, contaminates the next one in a way that is hard to notice.

**C. A first, B later if needed.** Measure the start-up time with A and add B only if
data collection turns out too slow.

Measured on 2026-12-06, from launching Gazebo, the terrain map, the detector and the
observation builder together to the first observation with terrain in it: 6.8, 7.0 and
7.1 s over three runs. Shutting down took 0.5 s. At 25 times real time, an episode of
245 s of simulated time takes about 10 s. With A and a guessed 5 s more for Nav2, an
episode takes 17 to 23 s; with B and a guessed 2 s reset, about 12 s. Over the 320
evaluation episodes and about 800 for imitation learning (a rough estimate), A costs 1.5
to 3 hours more in all, run unattended.

### Where the leader's state comes from

**A. Inferred from positions.** For example, the leader has stopped when slower than
0.1 m/s. It works on any data, but adds thresholds with debatable edges: whether a slow
walk is a stop, and when a backtrack begins.

**B. Recorded by the script.** The script knows what the leader is doing and publishes
it with the positions (ADR 0012). The state is the truth, with no inference error.

## Decision

**Restart everything for each episode (A).** The difference is a few hours of
unattended running over the whole project, and one leak from an incomplete reset would
make the whole evaluation untrustworthy.

**An episode starts and ends as follows.**

- Start: the team stands in single file on the trail with the gaps drawn for the
  episode (ADR 0012), and the robot in the middle of the team: 10 to 20 m behind the
  leader, with at least one member behind it. The start along the trail is drawn from
  the seed; the trail leaves about 20 m to vary it in.
- Warm-up: for the first 5 s of simulated time nobody moves, so that the terrain map,
  the costmaps and the detector have data. These rows are recorded but left out of the
  metrics. A real robot also stands still while it starts up.
- Normal end: 240 s after the warm-up, or when the leader reaches the end of the route,
  where the leader stops. Events are not cut short by the route's end.
- Early end, counted as a failure: the robot tips over (tilt over 60 degrees); it gets
  stuck for good (in the situation of the stuck metric below, it moves less than 0.5 m in
  30 s); or it leaves the map.
- Coming closer than 1.5 m to anyone does not end an episode; it is counted by the
  metrics. Ending it would cut short the data of a method after one mistake.

**The script records the leader's state (B).** Metrics that the requirements define by
geometry, such as "heading toward the leader" (an angle under 45 degrees), are still
computed from positions as defined.

**Metrics are computed offline** by a module in plain Python without ROS. It reads an
episode's `.npz` and writes one row per episode to a table. When a definition changes,
the metrics are computed again without running the simulation again. The 2D simulator
writes the same format and gets the same metrics. Confidence intervals across episodes
are computed in phase 4.

The recorded episode gains:

- each person's state from the script (walking, stopped, backtracking, resting,
  overtaking);
- the event: the scenario, the seed, whether the event triggered, when and for whom;
- the safety filter's command before and after filtering, and why it intervened
  (ADR 0014);
- why the episode ended.

People's velocities are differences of their positions. Positions are exact, so this
adds no noise. "Who is behind the robot" orders everyone by their distance along the
trail, found by projecting onto the trail line.

**The stuck metric is defined by the situation**, so that it means the same for every
method: the leader is in same-direction travel and more than 20 m from the robot, so
the rules say the robot should move, and the robot moves less than 0.1 m in 10 s.

## Consequences

- Each episode pays about 7 s of start-up. If data collection in phase 3 turns out too
  slow, a reset in place can be added then, with its own check that nothing carries
  over.
- `offroad_msgs/Person` gains the person's state, and the recorder saves it.
- The stuck metric's definition in the requirements changes to the one above.
- RMS jerk differentiates velocity twice, which amplifies high-frequency noise from the
  physics engine. The robot's true velocity is checked on the baseline's runs in phase 2;
  if noise dominates, a low-pass filter is added and recorded here.
- Each metric gets unit tests on small hand-made trajectories, for example a path
  between two members that must count as one pass.
- The start-up time was measured without Nav2, without the team's cylinders (ADR 0012)
  and with no policy running. It is measured again in phase 2.

## Implementation note (2026-12-06)

`offroad_episode` starts an episode when every node is ready, not when the simulation
starts. Gazebo runs over 20 times faster than real time from the moment it launches,
while the other nodes take about 7 s of real time to be ready: in the first runs that
was 385 s of simulated time. A warm-up counted from the team's first clock message would
have been over long before the detector or the recorder had any data.

The episode monitor publishes `/episode/status` (`offroad_msgs/EpisodeStatus`): waiting
until it has the robot's pose, the people, the detector's output and an observation with
seen terrain, and the team and recorder nodes are up; then running, with the simulated
start time; then ended, with the reason. The team stands still until the start and
counts its time from it, so the warm-up of 5 s follows the start as decided. The
recorder saves the start time and the end, and the metrics leave out rows before the
start and the warm-up. The decision is unchanged.

## Implementation note (2026-12-08)

Delays in simulated time. Gazebo runs as fast as it can, about 17 times real time, and
does not wait for the nodes, so every millisecond a node spends is 17 ms of simulated
time. With the safety filter driving the robot along the trail (phase 1c), the filter
stopped for people who had walked on: the costmap it reads was 1.6 to 1.7 s old in the
median and up to 2.6 s.

Two causes, measured stage by stage:

- The terrain map and the costmap plugin were built without optimization: CMake adds
  none when no build type is given. One camera frame took 43 ms of real time in the
  terrain map (tracing rays for drops 19 ms, reading the cloud 9 ms, sorting points into
  cells 9 ms), so at full speed it handled one frame in seven, every 0.7 s of simulated
  time. Built as Release it takes 3 ms and handles every frame. Both packages now
  default to Release.
- Nav2's costmap counts its update rate in real time: 10 Hz meant an update every 1.7 s
  of simulated time. The costmaps now update at 100 Hz, every 0.18 s.

Now the terrain behind the filter's decisions is 0.3 s old in the median and at most
0.6 s, close to a real robot's delay, at full speed: about 20 s of real time per 245 s
episode. Capping Gazebo's speed was measured too and not needed: settings of 10, 5 and
2 times real time ran at 2.9, 1.7 and 1.7 times, with 4 ms physics steps.

Still open: gaps between recorded rows. In 21 standing episodes, 2 had a gap of 6.4 and
12.7 s within 10 s of the start, where the terrain camera's clouds reached the terrain
map 13 s of simulated time late. The runner reports the largest gap of every episode;
the cause is looked into before the main evaluation. The decision is unchanged.

## Implementation note (2026-12-09)

The gaps between recorded rows came from the Gazebo bridge. Now and then, at any time
but mostly in the first 10 s, the bridge stalled for about 0.3 s of real time, in a pair:
about 1 s of simulated time and, soon after, 4 to 8 s. Gazebo ran on: its clock and the
terrain camera's clouds kept coming on its own side, and a second bridge for the clouds
passed them to ROS. The bridge itself dropped what arrived meanwhile, and since one
bridge carries every topic, /clock, /odom, /tf and the clouds all stopped. The robot
drove on its last command meanwhile, the safety filter's watchdog included, since it
counts simulated time; in the recording, a new robot position next to a stale person's
once showed an overlap that never happened.

With the clouds in a bridge of their own, the other bridge no longer stalled, but the
clouds' did: publishing the clouds caused it. Fast DDS, ROS 2's default middleware,
passes messages between processes on one machine through shared memory. Over UDP only
(`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`), with the `trail` method:

| | Shared memory and UDP | UDP only |
|---|---|---|
| Episodes | 60 (S1, three runs of seeds 100000 to 100019) | 55 (the same 20; S1 to S7 with seeds 100001 to 100005) |
| With a gap over 1 s | 9 (gaps of 4.1 to 8.3 s) | **0** |
| Largest gap | 8.3 s | **0.21 s** (rows come every 0.2 s) |
| Real time per episode, mean | 21.5 to 22.2 s | 21.1 to 21.2 s |

Why shared memory stalls on these messages was not looked into further. The development
image (and with it CI) sets the variable; outside it, it has to be set by hand. The
runner still reports the largest gap of every episode. The decision is unchanged.

## Implementation note (2026-12-09, ends)

Two of the ends changed with the metrics (ADR 0017):

- **Leaving the map holds once the robot's center is within 1 m of the terrain's edge.**
  It held only once the center was outside, but the wheels reach 0.44 m from it: a
  method driving straight off the trail reached the 40 m wide strip's edge at
  y = -19.7 m with its front wheels off the ground and tipped over first, in all 35 of
  its episodes. With the margin, 7 of 7 ended leaving the map at y = -19.0 m, the
  largest tilt 27.6 degrees. The trail stays within 10.7 m of the strip's center line,
  9.3 m from the edge.
- **The stuck end measures the leader's distance along the trail**, as the metrics do;
  it was a straight line. On Weasel Trail the two differ by at most 0.7 m at 20 m.

With `trail` over S1 and seeds 100000 to 100019 the ends are as before: 16 at the time
limit, 4 at the route's end. The decision is unchanged.

## Implementation note (2026-12-12, the rule program's start)

**The rule program's controller was not ready at the start.** The monitor started an
episode once the robot's pose, the people, the detections, an observation with terrain,
and the team, recorder and safety filter nodes were there. The rule program's controller
node (`offroad_control`, ADR 0018) activates its costmap first, which waits for the
robot's transforms; in a third to a half of the episodes it was still waiting at the
start, and the robot sent no command for 3 to 13 s while the team walked off. Over the
21 episodes of S1 to S7 with RPP:

| Batch | Episodes without a command after the start | Longest |
|---|---|---|
| Phase 2.c, RPP | 11 | 6.7 s |
| Phase 2.c, jerk limit | 7 | 13.1 s |
| Phase 2.c follow-up (#39) | 9 | 6.4 s |
| With the fix, twice | 0 | |

The monitor now also waits, for the rule program's methods, for a first command on
`/cmd_vel_raw`: the controller publishes zero commands from the moment it is active
(`require_command`, set by the episode launch for `rules_*`). `trail` and `forward` send
commands only once the episode has started, and start within a second anyway.

With the fix, the same configuration run twice gave the same mean range (0.874),
someone behind (0.956), correct stops (6 of 8) and robot-caused minimum gap (1.92 m), and
RMS jerk 0.443 and 0.446; blocking still varied, 6.5 and 7.4 s per episode. Before it,
two such runs differed by 0.03 in range and 1.4 s in blocking (ADR 0018, note of
2026-12-11). RMS jerk is about 0.03 higher than the batch of #39, as the robot now
starts with the team.

The numbers of phase 2.c and its follow-up (ADR 0017 and 0018, notes of 2026-12-11)
were measured with this fault. They are left as they are; the comparisons in them
paired the same episodes, and later batches start cleanly.


## Implementation note (2026-12-13, confidence intervals)

Confidence intervals come in phase 2.f, not phase 4: the relative thresholds are set from
them, and the requirements (section 6) ask for them from the first 10 runs per scenario
on. `compare_methods` (offroad_metrics) takes two metric tables, the baseline's and a
method's:

- **Paired** by scenario and seed. The team follows the same script whatever the robot
  does (ADR 0012), so the difference in each pair leaves out how hard that seed is.
  Episodes that do not pair, or were not saved, are an error, not left out.
- **A percentile bootstrap** of the mean difference, method minus baseline: 10 000
  resamples, 95 %. Many metrics are counts that are almost always 0, or bounded
  fractions; a t interval would assume a normal difference they do not have.
- **Stratified by scenario**: each resample draws every scenario's pairs from its own,
  as many as it has, so a resample is still 10 pairs of each.
- Over all scenarios together, which the acceptance (section 5.3) uses, and over each on
  its own, to find where a difference comes from; 10 pairs make those intervals wide.
- A metric empty in a pair leaves that pair out of it. A rate is the total of its count
  over the total of its base in each resample: `correct_stop_rate` is correct stops over
  evaluated stops, so an episode without one weighs nothing.

On the phase 2.f batch, S1 to S7 x 10 seeds, the teacher against the baseline, RPP:

| Metric | Baseline | Teacher | Difference, 95 % interval |
|---|---|---|---|
| In range | 0.830 | 0.871 | +0.040 [+0.014, +0.073] |
| Someone behind | 0.918 | 0.953 | +0.034 [+0.008, +0.066] |
| Correct stops | 19 of 26 | 20 of 25 | +0.07 [0, +0.18] |
| Minimum gap | 1.07 m | 1.14 m | +0.074 [+0.032, +0.120] m |
| Robot-caused minimum gap | 2.11 m | 2.14 m | +0.034 [-0.029, +0.097] m |
| Terrain interventions | 0.057 | 0.086 | +0.029 [-0.029, +0.100] |
| People interventions | 0.014 | 0 | -0.014 [-0.043, 0] |
| Blocking | 1.89 s | 1.17 s | -0.72 [-1.03, -0.44] s |
| RMS jerk | 0.648 | 0.485 | -0.162 [-0.203, -0.129] |
| Steering reversals per minute | 4.12 | 0.23 | -3.89 [-4.08, -3.71] |

Robot-caused close time, passes between, tip-overs and stuck events were 0 in every
episode of both.

Paired is not identical: the episodes of a pair differ by up to 0.4 s in length, as the
end at 240 s or at the end of the route falls on a different row. In S4 seed 100009 the
teacher's episode, 0.3 s longer, has a stop of the leader that the baseline's does not.
Whether a stop is evaluated also depends on the robot, through its deadline.

## Implementation note (2026-12-17): lockstep

ADR 0024 replaces running Gazebo as fast as it goes. The delays of the note of
2026-12-08 were not "close to a real robot's": they grew with the speed, which
differed between methods, and left ghosts of people in the terrain map. Episodes now
run in lockstep, with the perception 0.1 s late for every method; the episode starts
as before, once every node is ready, now after the coordinator's first step.
