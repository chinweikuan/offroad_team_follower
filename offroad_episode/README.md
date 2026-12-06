# offroad_episode

Episodes (ADR 0013): one launch for everything an episode needs, a monitor that starts
and ends it, and a runner that runs episodes one after another, each in a fresh
simulation.

```bash
cd ~/ws/src/offroad_team_follower   # run from the repository to record its commit
ros2 run offroad_episode run_episodes --scenarios S1 S4 --seeds 100000-100009 \
    --out /root/ws/runs/test
```

| Part | Use |
|---|---|
| `launch/episode.launch.py` | The world with the robot at the scenario's start, the terrain map, the detector, the observation, the team, the recorder and the monitor |
| `ending.py` | The end conditions, without ROS |
| `monitor_node.py` | `episode_monitor`: starts the episode when every node is ready and ends it, on `/episode/status` |
| `run_episodes.py` | `run_episodes`: one episode after another |

## Start

Gazebo runs over 20 times faster than real time from the moment it launches, and the
other nodes take seconds of real time to be ready. The monitor waits for the robot's
pose, the people, the detector's output, an observation with seen terrain, and the team
and recorder nodes. It then publishes the simulated start time; the team stands still
until then, and the warm-up of 5 s follows. In the runs below, Gazebo had run 385 to
400 s of simulated time by the start.

## End

| End | When | |
|---|---|---|
| `time` | 240 s after the warm-up | normal |
| `route` | The leader stopped at the end of the route | normal |
| `tipped` | The robot tilts more than 60 degrees | failure |
| `stuck` | The leader walks (same-direction travel) more than 20 m from the robot, for 30 s, and the robot stays within 0.5 m all along | failure |
| `left_map` | The robot is outside the terrain | failure |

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
| `<out>/<scenario>_<seed>.json` | Scenario, seed, method, the end and whether it is a failure, the start time, simulated and real seconds, the commit, whether the recording was saved, the largest gap between recorded rows and how many exceed 0.15 s |
| `<out>/logs/<scenario>_<seed>.log` | Everything the launch printed |

`method` selects what drives the robot. Until the baseline exists (phase 2) the only one
is `none`: the robot stands still, so episodes end stuck once the leader is 20 m away.

## Gaps

Gazebo runs as fast as it can and does not wait for the nodes. At 25 times real time,
10 Hz of simulated time is 250 Hz of real time, and a node that stalls for a quarter of
a second leaves over 6 s of simulated time without observations or new commands. The
runner reports the largest gap between rows; whether to throttle the simulation or step
it in lockstep is decided in phase 2, when a controller's delay can be measured.

## Tests

- `test/test_ending.py`: each end condition and its edges: not stuck while the leader
  stops or walks back, stays within 20 m, or in the warm-up; the stuck clock restarting
  when the situation breaks; and the seed ranges of the runner.
- `test/test_monitor_launch.py`: the monitor without a simulator: waiting until every
  input has arrived, then starting, then ending stuck 35 s later.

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
