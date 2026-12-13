# offroad_control

A Nav2 controller plugin (Regulated Pure Pursuit or MPPI) called on simulated time, for
the rule program of the baseline and the teacher (ADR 0018).

Nav2's `controller_server` runs its loop on a wall-clock rate, and episodes run the
simulation as fast as it goes, about 17 times faster than real time: at 20 Hz the command
would change about every 0.85 s of simulated time. `controller_node` does what
`controller_server` does for one controller, on a timer of simulated time: it owns a
local costmap, loads the controller and a goal checker with pluginlib, and every
1 / `controller_frequency` s of simulated time hands the controller the latest route and
speed limit and publishes its command on `/cmd_vel_raw`, which goes through the safety
filter (ADR 0014).

Every command changes by at most `max_linear_accel` (1 m/s^2) and `max_angular_accel`
(3 rad/s^2) per second, and the linear acceleration itself by at most `max_linear_jerk`
(2 m/s^3): stops, starts and new speed limits become S-curves
(`include/offroad_control/acceleration_limit.hpp`). It took a quarter off RPP's jerk
(ADR 0018, note of 2026-12-11). The safety filter after the node still stops at once.

The timer keeps its rate only while the computation keeps up with the simulation. The
node counts late ticks (more than 1.5 periods after the one before) and controller
failures, and logs the counts when it ends.

```bash
ros2 launch offroad_control controller.launch.py controller:=rpp   # or mppi
```

| Topic | |
|---|---|
| `plan` (nav_msgs/Path) | In: the route from the rule program (offroad_follower) |
| `speed_limit` (nav2_msgs/SpeedLimit) | In: the plan's speed limit, in m/s |
| `/odom` | In: the robot's velocity |
| `/cmd_vel_raw` | Out: the command, before the safety filter; `cmd_vel_topic` |

No route, or a speed limit of zero, gives a zero command without calling the
controller. Launch arguments `namespace` and `cmd_vel_topic` run it beside another one,
as the teacher in shadow mode does (`teacher`, `/teacher/cmd_vel`; ADR 0018). Its costmap reads the terrain map on `grid_map_topic`: the
map from point clouds (`/terrain/grid_map`) by default, the teacher's
(`/teacher/terrain/grid_map`, offroad_terrain) for the teacher.

| File | |
|---|---|
| `config/costmap.yaml` | The node, its limits, and its local costmap: 8 x 8 m, the terrain layer and inflation |
| `config/rpp.yaml` | Regulated Pure Pursuit, within the stand-in's limits: the chosen controller |
| `config/mppi.yaml` | MPPI, with the documented defaults but two, within the stand-in's limits |

## Notes

- The route must lie at the robot's height (offroad_follower does so). The controllers
  transform it into the robot's frame, which tilts with the slope, and a route at height
  0 with the robot 5.6 m lower came out meters off.
- MPPI reads `controller_frequency` and refuses a period longer than its `model_dt`; its
  `prune_distance` must reach past its horizon (top speed times 56 x 0.05 s), or it keeps
  well below the speed limit. With `vx_std` at its default 0.2 it still kept near 0.6 m/s
  under a limit of 1 m/s (navigation2#4970); at 0.4 it keeps up, but is no smoother than
  RPP.
