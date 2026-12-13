# offroad_description

Robot description of the follower: a Go2-sized quadruped body, and for Gazebo, a wheeled
stand-in for walking plus the sensors.

| File | Use |
|---|---|
| `urdf/go2.urdf.xacro` | The robot as on hardware: movable legs, no simulator parts |
| `urdf/go2_sim.urdf.xacro` | The robot in Gazebo: rigid legs, four hidden steered drive wheels, sensors |
| `src/swerve_drive.cpp` | The Gazebo plugin that steers and drives the wheels from `/cmd_vel` (ADR 0020) |
| `launch/description.launch.py` | `robot_state_publisher` for either model (`sim:=true`) |
| `launch/spawn.launch.py` | Spawn into a running world and bridge the topics in `config/bridge.yaml` |

## Frames

`base_footprint` is the root, on the ground under the trunk center (REP 120). `base_link`
is 0.45 m above it. Gazebo's OdometryPublisher publishes the true pose as `/odom` and
`odom -> base_footprint` (ADR 0006).

Sensor messages carry URDF frame names (`gz_frame_id`):

| Topic | Frame | Sensor |
|---|---|---|
| `/terrain_camera/points` | `terrain_camera_link` (x forward) | Depth camera for the terrain map |
| `/imu/data` | `imu_link` | IMU |
| `/lidar/scan/points` | `lidar_link` | 360° lidar, only with `extra_sensors:=true` |
| `/camera/image`, `/camera/depth_image`, `/camera/camera_info` | `camera_color_optical_frame` | RGB-D camera, only with `extra_sensors:=true` |

The sensors are ported from ros2_offroad_follower. People are detected geometrically
(ADR 0009), so by default the model renders only the terrain camera, which makes the
simulation about 7.7 times faster (`docs/verification/large_map_rtf.md`). The lidar and
RGB-D links and frames are always there; `extra_sensors:=true` adds their Gazebo sensors
and bridges their topics (`config/bridge_extra.yaml`).

## Drive

Each wheel turns on its own steering joint (ADR 0020). `SwerveDrive`, a Gazebo plugin
built here, takes a speed and a turn rate on `/cmd_vel`, turns every wheel toward the
direction its corner moves and rolls it at that speed, so turning drags no wheel
sideways. With skid steering, the stand-in before, the robot turned at 55 to 71 % of the
command on flat ground and on slopes locked facing up or down the slope; now it turns as
commanded on slopes up to 30 degrees and still holds 40.

The controllers command only speed and turn rate, so the robot never moves sideways. The
plugin changes speed by at most 1 m/s per second (ADR 0015): without a limit, a jump
from 0 to 0.6 m/s on a 16 degree climb tipped the stand-in over backwards.

Sourcing the workspace adds the plugin's directory to `GZ_SIM_SYSTEM_PLUGIN_PATH`;
`offroad_worlds`' `world.launch.py` adds it as well.

## Try it

```bash
gz sim -s -r --headless-rendering src/offroad_team_follower/offroad_description/test/worlds/flat.sdf &
ros2 launch offroad_description spawn.launch.py z:=0.05
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
```

## Tests

- `test/test_urdf.py`: without a simulator. `base_footprint` is the only root,
  `base_link` is 0.45 m above it, the four wheels touch z = 0, the default model has
  only the terrain camera and the IMU, every sensor frame exists with and without
  the extra sensors, and every wheel steers about z at its center, where the plugin
  expects it.
- `test/test_sim.launch.py`: in Gazebo on flat ground. The default sensors publish
  with their URDF frames and the extra ones do not publish, the terrain camera sees the
  ground at z = 0 in `base_footprint`, and the robot drives forward and stays upright.
- `test/test_slope.launch.py`: the robot holds a 40 degree slope facing up, down and
  across (ADR 0016).
- `test/test_turn_on_slope.launch.py`: across a 20 degree slope the robot turns at 90 %
  of the command or more, in place and while driving (ADR 0020).
- `test/test_swerve_kinematics.cpp`: each wheel's angle and speed, the speed while it
  still turns, the steering rate and the command limits, without Gazebo.
