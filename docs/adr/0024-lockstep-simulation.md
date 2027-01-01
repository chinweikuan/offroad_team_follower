# 0024. Lockstep simulation: a fixed perception delay instead of a fast clock

Status: Accepted
Date: 2026-12-17

Supersedes the reasoning of ADR 0013's note of 2026-12-08 that the delays at full speed
were "close to a real robot's".

## Context

Gazebo ran as fast as it could and did not wait for the nodes (ADR 0013). Every node's
real processing time then became simulated time multiplied by the simulation's speed.

**What it did.** Most of the terrain interventions of the design-2 validation batch
(9000 to 9009 x S1 to S6, 2026-12-15) were ghosts: lethal cells 1 to 2 m behind people
walking ahead, counted as terrain because they lay more than `CAUSE_RADIUS` from every
detected person. At full speed (9.7 times real time) the point clouds reached the
terrain map 0.30 s late in the median (0.54 s at the 95th percentile) and the map was
0.50 s old (0.74 s); slowed down, 0.016 and 0.032 s. The costmap stamps itself with
the time it is published, which hid its data's age. Ruled out on the way: the
classifier's thresholds, the cylinders' physics and rendered positions, and the terrain
map's update rate.

**The speed was not the same for every method.** The teacher and the baseline ran at
about 9 times real time, the student, with its network, at about 3: their comparisons
were made under different delays.

**Capping the speed.** Gazebo's real-time factor caps the speed. Alone, on S1 seed 9000
(baseline), with the latency of the terrain map from the recorder:

| Setting | Speed | Real time per episode | Map latency, 95th pct. | Ghost share |
|---|---|---|---|---|
| 4 | 1.7 x | 142 s | 0.076 s | 22 % |
| 5 | 1.8 x | 133 s | 0.084 s | 24 % |
| 6 | 2.1 x | 116 s | 0.136 s | 25 % |
| 9 | 3.2 x | 76 s | 0.160 s | 31 % |
| 10 | 3.9 x | 62 s | 0.192 s | 32 % |
| 12 | 6.0 x | 41 s | 0.312 s | 48 % |
| 15 | 9.2 x | 27 s | 0.524 s | 76 % |

Episodes run side by side made the latency unpredictable (four at once: 0.29 to 0.42 s
at the 95th percentile), so a capped speed meant one episode at a time.

**How much delay is real.** elevation_mapping_cupy maps a scan in 6.9 ms on a Jetson
Xavier (Miki et al. 2022); ANYmal's parkour stack received point clouds up to 250 ms
late and depth images 25 ms; DPL runs a 20 Hz LiDAR and about 30 ms of mapping. With a
10 Hz camera, 50 to 150 ms from the scene to the costmap is a fair range, and 0.25 s the
most a delay may be (the threshold used below).

**A sensitivity test** asked whether setting 10 (about 0.2 s) could replace setting 4:
the teacher and the baseline, 9000 to 9004 x S1 to S6 at both settings, paired, with
ADR 0021's margins. It failed: the teacher's RMS jerk rose by +0.046 [+0.014, +0.077]
against a margin of 0.044, the baseline's by +0.044 [+0.025, +0.064] against 0.063,
and its in range and someone behind were too uncertain to tell. Full speed against
setting 4, the positive control, showed the test could see a difference: jerk +0.111
(baseline) and +0.080 (teacher).

**The teacher's jerk rose too**, though its map comes from the DEM and does not wait for
point clouds. A search, by experiment:

- the commands themselves were rougher (+11.6 % for the teacher), not the robot's
  response to them: under a constant command (`forward`), the jerk of steady driving
  was 0.012 at both settings;
- not the costmap's update rate: at 1000 Hz instead of 100 (real time) it updated 179
  times per simulated second at setting 10, more than at setting 4 (55), and the jerk
  did not change (+0.000 [-0.039, +0.043]);
- not the route's age, the safety filter, missing commands or the recorder's sampling;
- not the controller's irregular ticks at setting 10 (correlation +0.01 [-0.03, +0.05]
  with the command's second difference), only at setting 15;
- partly the rhythm between the rule program's decisions (every 0.1 s) and the
  controller's ticks (every 0.05 s): at setting 10, 3.4 % of decisions were used for one
  tick or three instead of two, and the commands around them carried 11 % of the
  command's jerk in 4.7 % of the ticks, about a quarter of the rise.

The rest was not found. It mattered beyond setting 10: if the asynchrony itself adds
jerk, setting 4 has some of it too, in every method.

## Options

### A. Setting 4

Run one episode at a time at setting 4. Known (142 s an episode, 0.08 s), but the delay
is whatever the computer gives, setting 4 itself was never checked against slower runs,
and nothing runs side by side.

### B. Setting 4 and a delay buffer

Hold each terrain map back to a fixed age above the natural delay, say 0.15 s. The
delay becomes a parameter, at little cost; the speed, the jerk and the one-at-a-time
limit stay.

### C. Lockstep

Step Gazebo a short time at a time, run every node's work for the step, and step again;
add a designed delay where a real robot has one. This is how learning simulators treat
time: Isaac Lab steps physics and policy together and buffers actions to simulate
communication delay; Xie et al. (2020) simulated latency with a FIFO buffer and found
policies trained without it failed beyond 17 ms; MMDR (Imai et al.) randomizes the
delays of depth images and proprioception; PX4's software-in-the-loop runs in lockstep
with Gazebo. It costs the most work, and its speed was unknown.

## Options and decisions

### The approach

**C**, the user's choice: the delay is the experimenter's, the same for every method
and every run, as in the work it follows; it may remove some of the jerk; and
episodes can run side by side, since the computer's load no longer changes them.

### How Gazebo is stepped

- **A. A coordinator outside Gazebo** calls its world control service.
- **B. A Gazebo system that blocks** until the nodes are done, as PX4 does.

**A.** Gazebo's own services; easier to debug. Stepping a bare world with the robot and
its camera took 3.3 ms of real time per 0.05 s step (12.5 times real time), so the
service is not the bottleneck. B stays possible if it becomes one.

### The step

- **A. 0.05 s, the controller's period.**
- **B. 0.1 s, the sensors' and the rule program's.** Half the coordination; the
  controller's second tick would again be unsynchronized.
- **C. A physics step.**

**A**, so that every controller tick is in step. Physics steps go from 4 to 5 ms (ten to
a step); the camera renders on simulated time already (gz-sim issue 2669), every 0.1 s
exactly.

### The order within a step

At the same simulated time every node's timer fires at once, in its own process: run
twice, the rule program would read the step's detections in one run and the last
step's in the other.

- **A. One step late for every node.** Fast, but the delays add up along each chain:
  0.15 s for the teacher, 0.25 s for the baseline, 0.35 s for the student, unequal and
  beyond 0.25 s.
- **B. One after another within the step.** No added delay; slow.
- **C. Perception with a fixed delay, decisions in order.** The perception (point
  cloud, terrain map, detections) takes a delay D and is made while the simulation goes
  on; the decision chain, a few milliseconds a node, runs in order within the step.

**C.** One delay, the same for every method, in the shape of the work above.

### The perception's delay D

**0.1 s, fixed.** In the middle of the fair range, two steps for the perception to run
beside the simulation, and comparable with setting 4 (0.08 to 0.15 s). Measured: 0.2 s
was barely faster (1.22 against 1.19 times real time), as expected once 0.1 s covers a
frame's processing. Random delays, and runs at other delays, are left for a later study
of robustness.

### The detections

**Delayed by D too**, as the same camera frame. With the map late and the detections on
time, the costmap shows a person 0.15 m behind where the detections put them, and the
filter would call the gap terrain: the ghosts again.

### The teacher

**No delay.** It is the privileged reference: true positions, the DEM without blind
spots, and the present. Its commands still go through the safety filter, which reads
the delayed observation.

### Reproducibility

The first measure, on the teacher alone, found two runs of the same episode apart by at
most 0.54 mm, and the criterion was set: **the main metrics the same, the robot within
1 cm** (at setting 4 two runs differed by up to 0.805 m). Its cause, thought to be
floating point in the physics, was not: the baseline, measured later (2026-12-17),
differed by up to 27 cm between runs, with different metrics (terrain interventions 0
and 1, reversals 6.2 and 6.7 a minute), as a difference of 1e-7 m grew by itself. Four
kinds of race were found, each by finding the first value to differ between runs:

1. **A cloud before the first step.** Gazebo, paused, sends a point cloud at its start;
   whether the terrain map node's subscription was connected in time decided whether
   the map had one scan more. The node leaves out clouds taken before its start.
2. **Gazebo's state in a stage.** The odometry and the robot's transform come from
   Gazebo, not from a stage, so nothing made them arrive before a tick: the controller,
   the team and others now and then worked from the step before's (0.02 s older). A
   stage now waits for those of its step: the latest at or before its time
   (`odom_time`; Python `needs_odometry`, `needs_transform`; C++ `odomTime`,
   `waitFor`). A Python participant that reads `/odom` or `/tf` without saying so
   does not start.
3. **Arrived is not taken.** A report waits until the subscribers hold the outputs, but
   an rclcpp executor takes ready messages in no set order: the controller now and
   then took the tick before the step's plan. The C++ nodes take their inputs from
   earlier stages in the tick, from an executor of their own (the controller's plan,
   speed limit and odometry; the teacher map's people; the observation costmap, whose
   ticks come to a node of its own). rclpy takes ready subscriptions in the order they
   were made, and a Python participant subscribes to the ticks last.
4. **The first tick.** The odometry of the first step was sent while participants were
   still connecting; one that missed it waited for it in vain. The coordinator takes
   one more step before the first tick, and a stage that waits for its inputs more than
   5 s of real time runs without them, with a warning.

With these, two runs of the teacher and the baseline in S1 to S3 (seed 9000, six
episodes side by side, twice) were **identical in every recorded value** of every
episode, and as fast as before (415 to 429 s an episode). Then all six scenarios with
seeds 9001 and 9002, both methods, 24 episodes run twice (383 to 462 s an episode):
every simulated value the same in all 24 pairs. One measured value was not:
`terrain_map_received`, the recorder's clock when a terrain map arrives, read 15 ms
early for one map in each of two episodes (2 of 116,532), because the map came before
the last of the step's `/clock` messages. The map, its stamp and all that followed
were the same. The criterion stands; the runs meet a stricter one.

## Decision

Episodes run in lockstep (`lockstep:=true`): `offroad_lockstep`'s coordinator steps
Gazebo 0.05 s at a time and runs every node's work for the step in a fixed order; the
perception comes 0.1 s late (`perception_delay`), the decisions in order within the
step, the teacher without delay. Episodes may run side by side.

## Consequences

- **How it works**, in `offroad_lockstep`:
  - Seven groups of stages per step; the stages of a group run at once: (1) the terrain
    map of D ago and the people; (2) the detector, the teacher's map and the
    observation's costmap; (3) the observation; (4) the decision; (5) the controller,
    and on odd steps the team moving the people; (6) the safety filter; (7) the recorder
    and the monitor. Most stages run on even steps only (every 0.1 s).
  - The coordinator ticks a stage (`/lockstep/tick`, `std_msgs/Header`) and waits for
    every node of it to report (`/lockstep/done`). A node reports only once every
    subscriber has its messages (`wait_for_all_acked`), and works only once its own
    clock has the step's time; its tick subscription is made last, so the messages that
    came with the tick are taken first. Every stage is ticked, also the filter and the
    terrain map, which work on messages: one that reported on the message would report
    at its own clock's time, which may lag the step's (the baseline stopped at 35.05 s
    so).
  - Gazebo's drive counts the commands it has received (`/lockstep/drive_ack`); the
    coordinator steps only once it has the step's.
  - Nav2's costmaps update on the tick: `update_frequency: 0` stops Nav2's own loop,
    which counts real time (`rclcpp::WallRate`). The controller updates its costmap
    before each command, and the observation's costmap is a node of its own
    (`offroad_costmap/observation_costmap_node`) in place of Nav2's. A costmap with its
    loop off does not finish activating (it waits for a first update), so a thread
    updates it until then.
  - The team moves the people half a step ahead, so the camera's frame at an even step
    shows them where the team says they are.
  - Lockstep is on for a node when its parameter `lockstep` is true, by default from the
    environment variable `OFFROAD_LOCKSTEP`, which `episode.launch.py` sets: a
    launch-wide `SetParameter` replaced other nodes' parameters, the team's seed among
    them.
  - Before its first step the coordinator waits for every node but the costmaps', which
    activate only once the robot's transform exists; after it, it sends that transform
    again every second until they are ready: one that started listening late, with six
    episodes starting at once, would never get it while Gazebo stands.
- **Speed.** One episode alone: 213 s of real time for 245 s (1.19 times real time),
  slower than setting 4 (142 s). Side by side, each in its own ROS domain: three in
  245 s (82 s an episode), six in 411 s (69 s an episode), every map 0.100 s late at the
  50th and 95th percentiles in all of them, and the same episodes within 2.2 mm of their
  runs alone. Six took 7.4 GB of the container's 11.7; the student's network needs more.
  Per step, the stages cost 3 to 8 ms of real time each, mostly the round trip of tick,
  acknowledgement and report.
- **Every result so far was made without it**, under delays that depended on the speed:
  phase 2's batches, the design-2 validation, the behavior-cloning data. They are run
  again. On the sensitivity test's 30 episodes (S1 to S6, seeds 9000 to 9004, paired;
  2026-12-17), lockstep against setting 4:
  - RMS jerk fell 43 % for the teacher (0.248 against 0.435, difference -0.187, 95 %
    CI [-0.225, -0.152]) and 18 % for the baseline (0.517 against 0.633, [-0.134,
    -0.098]): the asynchrony made jerk at setting 4 too, not only at 10;
  - the teacher's task metrics were unchanged; the baseline's following improved
    (in range 0.898 against 0.862, [+0.000, +0.094]);
  - the teacher's lead over the baseline in range went from +0.029 (setting 4) and
    +0.051 (setting 10) to -0.007: part of it was the baseline's loss to the varying
    delays. Its lead in jerk grew, from -0.197 to -0.269.
  Every episode's perception delay was 0.100 s at the median and the 95th percentile,
  with four episodes side by side. These episodes ran before the races under
  Reproducibility were fixed; none of them had the cloud before the first step, and the
  differences between runs that the others made (about 0.01 in RMS jerk) are small
  against these. The data is collected again with the fixes.
- **Supported**: the rule program with RPP or MPPI (`rules_*`, `teacher_*`,
  `baseline_*`), with or without the teacher in shadow, and the student (since ADR
  0023's work: it decides on the `decide` tick from the step's observation). Not:
  `none`, `forward` and `trail`; nor the student with `oracle:=true`, which passes on
  the shadow teacher's decision of the same stage, taken before or after its own.
  The student's runs were repeated only with an untrained network, which stands still
  (S1 to S3, identical): its decisions, not yet its driving. The first trained one is
  run twice before DAgger and the evaluation use it.
- **D is a multiple of 0.1 s**, the detector's period (`delay_steps`). Other values need
  the detector to work every step.
- **Still open**: whether the terrain map's reliable subscription (this record's work, below) is needed, which was measured
  while stray processes loaded the computer.
- **Also in this record's work**, without lockstep too: `slope_step` is about three
  times faster (7.4 to 2.4 ms a scan, identical cell by cell, `test_slope_step`); the
  terrain map's viewer clouds are built only when someone listens; it subscribes to
  point clouds reliably; the recorder saves every terrain map's stamp and arrival
  (`terrain_map_stamps`, `terrain_map_received`); worlds are written once per set of
  parameters, so episodes started together do not overwrite each other's.

## Note (2026-12-21): known issue, an episode stuck at its first step

Three times in about 1300 lockstep episodes, the coordinator waited for the clock at
0.05 s until the episode's 1200 s timeout, and the episode was not saved: the BC batch's
S4 9 (run again, it did not recur) and round 4 of ADR 0023's DAgger, S5 4014 and S4
4016. Its log matches a good episode's up to there: Gazebo's clock arrived, the robot
was seen, the first step was asked for and the request answered; then the clock at
0.05 s and that step's odometry did not both arrive. The policy had not yet been
asked anything. Which of the two was missing was not logged, nor the request's answer.

The wait's warning now gives the clock, the odometry and the answer of the last step
request, which changes no step: two recorded episodes run again with it were the same
to the bit (a development episode, and a collection episode with the teacher's shadow).
A fix comes once a stuck episode shows which was missing; it must leave every other
episode the same to the bit, checked by running recorded ones again, so that what was
run before stays comparable. Until then an episode not saved is run once more when it
is only evaluated; in collection, a rerun would change the data the next rounds were
trained on.

## Note (2026-12-23): known issue, episodes saved after the timeout

In the development set of ADR 0023's 30 checkpoints (1800 episodes), 10 episodes ended
by the 1200 s real-time timeout and were saved, as failures: the rerun of evaluation
episodes looked only for those not saved. Two ways:

- In one run of 10 seeds, the first episode's robot spawn (`create`) died, and the
  coordinator waited for Gazebo's clock until the timeout, not saved. In each of the
  9 after it, the episode monitor logged its end at 245 s of simulated time, but
  `run_episodes` never received it, and the episode went on to the timeout (622 s
  simulated). `run_episodes` keeps one ROS node for all its episodes, with a new
  subscription each; why it stopped receiving after the first was stopped is not
  known.
- In one episode, the coordinator waited for the drive's acknowledgement of step 194
  (9.7 s) until the timeout; this wait's warning does not yet give the detail that the
  clock's does.

Run again, all 10 ended normally. Earlier, the Mac's sleep on 12-18 had also left 6
behavior-cloning episodes saved after the timeout, partial; they were replaced then.

Until fixed, an evaluated episode is run once more when it is not saved or ended by the
timeout, and a batch is checked for both before its numbers are used; a run is done
with the Mac awake. The fix, with the first step's, must leave every other episode the
same to the bit.
