# offroad_lockstep

Lockstep simulation (ADR 0024): a coordinator steps Gazebo 0.05 s at a time and, between
steps, runs every node's work for the step in a fixed order, so that delays are the
ones designed (the perception 0.1 s late) and the same in every run, whatever the
computer's load.

```bash
ros2 run offroad_episode run_episodes --scenarios S1 --seeds 9000 --out /tmp/ls \
    --method teacher_rpp --launch-args lockstep:=true perception_delay:=0.1
# Side by side: each runner in its own ROS domain (run_episodes gives each episode its
# own Gazebo partition).
ROS_DOMAIN_ID=41 ros2 run offroad_episode run_episodes ... &
ROS_DOMAIN_ID=42 ros2 run offroad_episode run_episodes ... &
```

| Part | Use |
|---|---|
| `schedule.py` | The stages of a step, their groups and when they run, without ROS |
| `coordinator_node.py` | `coordinator`: steps Gazebo through its world control service and ticks the stages |
| `participant.py` | A Python node's side: works on its stage's ticks instead of a timer, reports done |
| `include/offroad_lockstep/participant.hpp` | The same for C++ nodes |

## Protocol

The coordinator ticks a stage on `/lockstep/tick` (`std_msgs/Header`: the stage's name
and the step's time); each node of the stage works, waits until every subscriber has
its messages, and reports on `/lockstep/done` (its name and the time). Until its first
tick a node announces itself on `/lockstep/ready`. Gazebo's drive counts the commands
it has received on `/lockstep/drive_ack`.

| Group | Stages (every 0.1 s unless said) |
|---|---|
| 1 | `perception` (the terrain map of 0.1 s ago), `people` (the team's positions now) |
| 2 | `detect`, `teacher_map`, `obs_costmap` |
| 3 | `observe` |
| 4 | `decide` (rule program) |
| 5 | `control` (every 0.05 s), `move_people` (in between, the people's next positions) |
| 6 | `filter` (every 0.05 s) |
| 7 | `record`, `monitor` |

A node is in lockstep when its parameter `lockstep` is true; the default comes from the
environment variable `OFFROAD_LOCKSTEP`, which `episode.launch.py lockstep:=true` sets.

## Rules for a node in lockstep

Two runs of an episode are identical only if every node works from the same inputs
(ADR 0024, Reproducibility):

- **Inputs from earlier stages.** Python: call `Participant.start()` after the node's
  other subscriptions, so the ticks are taken after the messages that had arrived (rclpy
  takes ready subscriptions in the order they were made). C++: an executor takes ready
  messages in no set order, so subscribe to them in a callback group of an executor of
  the node's own and `spin_some()` it at the start of the tick.
- **Gazebo's odometry and transforms**, which come from no stage: wait for those of the
  step, the latest at or before its time (`odom_time`). Python: `needs_odometry()` and
  `saw_odometry(stamp)` at the end of the odometry callback, `needs_transform(buffer,
  target, *sources)`; a participant that reads `/odom` or `/tf` without them does not
  start. C++: `offroad_lockstep::odomTime()` and `waitFor()`.
- **Nothing from before the first step**: the terrain map node leaves out clouds taken
  before its start.
