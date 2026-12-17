# offroad_episode

Episodes (ADR 0013): one launch for everything an episode needs, a monitor that starts
and ends it, and a runner that runs episodes one after another, each in a fresh
simulation.

```bash
cd ~/ws/src/offroad_team_follower   # run from the repository to record its commit
ros2 run offroad_episode run_episodes --scenarios S1 S4 --seeds 100000-100009 \
    --out /root/ws/runs/test
ros2 run offroad_episode run_episodes --scenarios S6 --seeds 100001 --out /tmp/b \
    --method baseline_rpp --launch-args memory_time:=0.0
```

`--launch-args` passes `name:=value` arguments on to `episode.launch.py`, and the
episode's json records them.

`lockstep:=true` runs the episode in lockstep (ADR 0024, `offroad_lockstep`), with the
perception `perception_delay` s late (0.1, a multiple of 0.1): the delays no longer
depend on the computer, and episodes can run side by side, each runner in its own ROS
domain.

| Part | Use |
|---|---|
| `launch/episode.launch.py` | The world with the robot at the scenario's start, the terrain map, the detector, the observation, the team, the safety filter (offroad_safety), the method, the recorder and the monitor |
| `ending.py` | The end conditions, without ROS |
| `monitor_node.py` | `episode_monitor`: starts the episode when every node is ready and ends it, on `/episode/status` |
| `run_episodes.py` | `run_episodes`: one episode after another |
| `forward_node.py` | `forward`: a test method that drives straight ahead |

## Start

Gazebo runs over 20 times faster than real time from the moment it launches, and the
other nodes take seconds of real time to be ready. The monitor waits for the robot's
pose, the people, the detector's output, an observation with seen terrain, and the team,
recorder and safety filter nodes; for the rule program (`rules_*`, `baseline_*`) also a
first command on `/cmd_vel_raw`, which its controller sends once active. It then
publishes the simulated start time; the team stands still
until then, and the warm-up of 5 s follows. In the runs below, Gazebo had run 385 to
400 s of simulated time by the start.

## End

| End | When | |
|---|---|---|
| `time` | 240 s after the warm-up | normal |
| `route` | The leader stopped at the end of the route | normal |
| `tipped` | The robot tilts more than 60 degrees | failure |
| `stuck` | The leader walks (same-direction travel) more than 20 m ahead along the trail, for 30 s, and the robot stays within 0.5 m all along | failure |
| `left_map` | The robot's center is within 1 m of the terrain's edge, before its wheels can go over it | failure |

Coming close to people ends nothing; the metrics count it.

## The runner

For each scenario and seed, `run_episodes` launches `episode.launch.py` in its own
process group and Gazebo partition and waits for `/episode/status` to say it ended. It
then sends SIGINT to the launch, which passes it on to the nodes once, so the recorder
saves, and kills whatever is left after 30 s. An episode that does not end within
`--timeout` seconds of real time (180 by default), or whose launch exits on its own, is
recorded as `timeout` or `crashed`, and the next one runs anyway.

| File | Content |
|---|---|
| `<out>/<scenario>_<seed>.npz` | The recording (offroad_observation), with the start and the end |
| `<out>/<scenario>_<seed>.json` | Scenario, seed, method, launch arguments, the end and whether it is a failure, the start time, simulated and real seconds, the commit, whether the recording was saved, the largest gap between recorded rows and how many exceed 0.15 s |
| `<out>/logs/<scenario>_<seed>.log` | Everything the launch printed |

`method` selects what drives the robot, always through the safety filter (ADR 0014).
The rule program (ADR 0018) with Nav2's RPP or MPPI controller: `baseline_rpp` and
`baseline_mppi` on the baseline's inputs, remembering people out of sight
`memory_time` s (30 by default; phase 2.d); `teacher_rpp` and `teacher_mppi` on the
teacher's, true inputs and the terrain map from the DEM (phase 2.e); `rules_rpp` and
`rules_mppi` on true inputs but the map from point clouds, which separates what the
terrain map alone changes. `--launch-args teacher_shadow:=true` also runs the teacher
in shadow mode beside any method (ADR 0018): the rule program and RPP in the `teacher`
namespace on the teacher's inputs, its command recorded as `teacher_cmd` and never sent.
DAgger's labels come from it (phase 3). Three more are test methods, none of them
compared:

| Method | |
|---|---|
| `none` | Nothing: the robot stands still, so episodes end stuck once the leader is 20 m away |
| `forward` | Straight ahead at 0.5 m/s from the end of the warm-up, to give the filter something to stop |
| `trail` | Along the trail's center line at 0.6 m/s (pure pursuit, 1.5 m ahead), ignoring the team, to check the terrain along the route (ADR 0015) |

## Measured with `forward`

On 2026-12-07 in the container, S1, S4 and S7 with seeds 100000 to 100002, 9 episodes in
1 min 35 s: all ended stuck after 48 to 76 s of simulated time, every recording saved,
no gap between rows over 0.20 s. The robot drove 0.1 to 10.6 m until the filter stopped
it for terrain, with 1 to 6 terrain interventions per episode and no people
interventions.

Two findings beyond the filter:

- **Steep trail.** In 3 episodes (S1 and S4 with seed 100000, S7 with 100001) the filter
  stopped the robot at the start. There the trail is 24 to 26 degrees steep in the
  elevation model, and the terrain costmap made 25 degrees lethal (ADR 0007), so cells
  ahead were lethal. Along the whole trail the slope's median is 12.8 degrees, its 99th
  percentile 26.7 and its maximum 29.7; 2.8 % of it is steeper than 25 degrees. ADR 0015
  raised the thresholds; the `trail` method now drives the whole route.
- **People walked through the robot.** The cylinders have no collision and the team
  scripts did not avoid the robot, so members walking along the trail passed through
  it: in 5 of the 9 episodes someone overlapped the robot. People now step around it
  (ADR 0012, note of 2026-12-07). Run again on 2026-12-07, the same 9 episodes with
  `none` and with `forward` had no overlap: the closest anyone came was 0.46 m, body to
  body, and the closest the robot drove to anyone, 0.48 m.

## Delays and gaps

Gazebo runs as fast as it can, about 17 times real time, and does not wait for the
nodes: every millisecond a node spends is 17 ms of simulated time. Measured on
2026-12-08 at full speed, with the robot driving along the trail (ADR 0013, note of
2026-12-08):

| | Before | Now |
|---|---|---|
| Terrain map, one camera frame | 43 ms of real time; every 0.7 s of simulated time | 3 ms; every frame, 0.1 s |
| Costmap update | every 1.7 to 1.9 s of simulated time | every 0.18 s |
| Age of the terrain behind the safety filter's decisions | 1.6 to 1.7 s (median), up to 2.6 s | 0.3 s (median), up to 0.6 s |

The terrain map and the costmap plugin were built without optimization (no CMake build
type), and the costmaps' update rate counts real time. Both packages now build as
Release unless told otherwise, and the costmaps update at 100 Hz.

Gaps between recorded rows of 4 to 8 s of simulated time, in about one episode in six,
came from the Gazebo bridge: publishing the terrain camera's clouds through Fast DDS's
shared memory stalled it for about 0.3 s of real time, and every topic it bridged stopped.
The development image now runs Fast DDS over UDP only (ADR 0013, note of 2026-12-09).
The runner still reports the largest gap of every episode.

## Tests

- `test/test_ending.py`: each end condition and its edges: not stuck while the leader
  stops or walks back, stays within 20 m, or in the warm-up; the stuck clock restarting
  when the situation breaks; and the seed ranges of the runner.
- `test/test_monitor_launch.py`: the monitor without a simulator: waiting until every
  input has arrived, then starting, then ending stuck 35 s later.
- `test/test_monitor_command_launch.py`: with `require_command`, starting only once a
  command has arrived too.

The safety filter's own tests are in offroad_safety.

The runner and the launch need Gazebo and a minute or more per batch, so they are checked
by hand (below), not in CI.

## Measured

On 2026-12-06 in the container, with `method none`:

- S1 and S2, seed 100000: started at 385.6 and 398.7 s of simulated time, ended stuck
  48.4 s later; 9.2 to 9.5 s of real time each, start-up and shutdown included; no
  process left over. The recording has 487 rows from 0.1 s before the start to the end;
  nobody moved in the warm-up, and the leader walked 30.3 m after it.
- S1 to S7, seeds 100001 to 100003, 21 episodes in 3 min 26 s: all ended stuck after 45
  to 58 s of simulated time, 9.5 to 10.2 s of real time each, every recording saved.
  20 had no gap between rows over 0.20 s; one (S3, 100003) had a gap of 6.63 s.
- Before the fix of the costmap's transform timeout (below), 1 of 7 episodes never
  started.

The observation's costmap is a Nav2 lifecycle node that waits for the robot's transform
when it activates, with a timeout in simulated time. Simulated time jumps by minutes when
`/clock` starts, which used up the timeout whenever the clock came before the transform,
and the costmap never activated. Its `initial_transform_timeout` is now 10^6 s, here and
in offroad_costmap's configuration.
