# offroad_observation

What the student policy sees, and a recorder that saves it with the actions and the
ground truth for training and evaluation. The format is set by ADRs 0006, 0009 and 0010.

`observation_builder` publishes `/observation` (`offroad_msgs/Observation`) at 10 Hz:

| Part | Source | Content |
|---|---|---|
| Self | `/odom` | Linear and angular velocity, roll and pitch |
| Leader | `/team/ground_truth`, as the beacon | x, y relative to the robot |
| Members | `/team/detections` (offroad_perception) | One slot per member in `member_ids` order: detected, zone, x, y; 0 when not detected |
| Terrain | `/observation_costmap/costmap_raw`, `/terrain/grid_map` | 16 x 16 cells of 0.75 m around the robot, rotated with it: highest cost, fraction seen |
| Leader's path | `/team/ground_truth` as the beacon, `/team/detections`, `/odom`, `/episode/status` | The baseline's breadcrumbs (ADR 0018) relative to the robot, from 10 m behind it to the far end, about 1 m apart; from the episode's start (ADR 0022) |

The pose from `/odom` only places the terrain grid and makes the leader's position
relative; the observation holds only relative and local information (ADR 0006).
History is left out: the recorder keeps the sequence, and training decides how many
steps to stack.

The leader's path is what the baseline follows, built here with the baseline's own code
(offroad_follower's `Breadcrumbs` and `first_path`) and inputs, so that the student has
it whatever method drives (ADR 0022). The observation's version 2 adds it; the vector is
the same as in version 1.

The terrain costs come from a second costmap with the terrain layer only
(`config/observation.yaml`), so they leave out inflation and do not change when the
baseline's Nav2 is tuned. Unseen ground is free in a costmap (ADR 0007), so the seen
fraction comes from the terrain map, where unseen cells have no elevation. Each cell is
sampled at 8 x 8 points 0.094 m apart, close enough that no 0.15 m costmap cell slips
between them at any heading.

`episode_recorder` adds a row per observation and saves `<output_dir>/<episode>.npz` when
it stops; one run is one episode. Each row has the observation (its fields and the
policy vector), the latest `/cmd_vel`, the method's command before the safety filter and
why the filter changed it (`/safety/filter`, ADR 0014), the teacher's command in shadow
mode (`/teacher/cmd_vel`, NaN without it; ADR 0018), the robot's true pose and
velocity, and every person's true position and state. The response of a method driven by
the observation to row k usually arrives after it, in row k + 1; the teacher computes at
20 Hz from its own inputs, and its command in row k is the nearest in time
(offroad_learning). Once per file it also keeps the episode's start and end (`/episode/status`) and
the scenario's event (`/team/event`); rows before the start and its 5 s warm-up are not
part of the episode's metrics. A file is written under a temporary name and renamed
when complete, and a second SIGINT during the save is ignored, so a file that exists is
whole.

| Part | Use |
|---|---|
| `terrain_grid.py` | The terrain channels, without ROS; a 2D simulator can reuse it |
| `leader_path.py` | The leader's path, without ROS |
| `vector.py` | The observation as the network's input vector, with a layout version |
| `builder_node.py`, `recorder_node.py` | The nodes |
| `launch/observation.launch.py` | The terrain-only costmap and the builder |
| `launch/recorder.launch.py` | The recorder |

```bash
ros2 launch offroad_worlds world.launch.py
ros2 launch offroad_terrain terrain_map.launch.py
ros2 launch offroad_perception people_detector.launch.py
ros2 launch offroad_observation observation.launch.py
ros2 launch offroad_observation recorder.launch.py output_dir:=/tmp/episodes
```

`offroad_episode` starts all of these, and the team, for one episode.

`/team/ground_truth` comes from the team script (`ros2 launch offroad_team team.launch.py`).

## Tests

- `test/test_terrain_grid.py`: cell layout, a lethal cell shows where it is at any
  heading, no single costmap cell is missed at 13 headings, highest cost wins, seen
  fractions, the grid's corners outside the maps, and the vector layout.
- `test/test_observation_launch.py`: the launch with a real costmap node, fed a terrain
  map with a ledge and an unseen patch: velocities, the leader, member slots, the ledge in
  one cell with no inflation around it, the unseen patch, and the leader's path as the
  baseline starts it.
- `test/test_leader_path.py`: the same path as the baseline's, step for step, in the
  robot's frame; from behind the robot to the leader; a new episode starting it again.
- `test/test_recorder_launch.py`: the saved file's fields, shapes and alignment, the
  people's states, the filter's command and cause, the teacher's command, the leader's
  path padded with NaN, the episode's start and end, the event, and no partial file left.

## Limits

- Highest cost per cell is pessimistic on rough ground. On the real terrain at the
  start, the median of mostly seen cells was 146 and 11 % were lethal, while the trail
  itself costs about 35 at full resolution.
- The commands recorded are whatever was last on `/cmd_vel`, `/safety/filter` and
  `/teacher/cmd_vel`.
- Episodes are kept in memory and saved once, at the end: a crash loses the episode.
- The leader's path keeps no more than 64 points (`PATH_POINTS`), the leader up to about
  54 m ahead; in the first episodes it had 21 to 28.
- It is the baseline's algorithm on the baseline's inputs, but not the baseline's own
  path. The builder's and the follower's 10 Hz steps fall at other moments, up to 0.1 s
  apart, so each lays a breadcrumb where the leader was at its own step: up to 8 cm
  apart at the leader's 0.8 m/s, against 0.2 m for the path's median distance from the
  trail. The builder also places detections with the pose now, the follower with the
  pose at their time; detections only start the path (`first_path`), at the episode's
  start, when the robot stands still, so this makes no difference. One node computing
  the path for both would remove the 8 cm, but change the baseline's inputs, which
  would have to be measured again; the student trains and drives on the builder's.
