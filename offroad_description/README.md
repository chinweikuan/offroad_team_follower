# offroad_description

Robot description of the follower: a Go2-sized quadruped body, and for Gazebo, a wheeled
stand-in for walking plus the sensors.

| File | Use |
|---|---|
| `urdf/go2.urdf.xacro` | The robot as on hardware: movable legs, no simulator parts |
| `urdf/go2_sim.urdf.xacro` | The robot in Gazebo: rigid legs, four hidden drive wheels (skid steering), sensors |
| `launch/description.launch.py` | `robot_state_publisher` for either model (`sim:=true`) |
| `launch/spawn.launch.py` | Spawn into a running world and bridge the topics in `config/bridge.yaml` |

## Frames

`base_footprint` is the root, on the ground under the trunk center (REP 120). `base_link`
is 0.45 m above it. DiffDrive publishes `odom -> base_footprint`, so in `odom` the ground
under the robot is at z = 0.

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

The drive changes speed by at most 1 m/s per second (ADR 0015): without a limit, a jump
from 0 to 0.6 m/s on a 16 degree climb tipped the stand-in over backwards.

## Try it

```bash
gz sim -s -r --headless-rendering src/offroad_team_follower/offroad_description/test/worlds/flat.sdf &
ros2 launch offroad_description spawn.launch.py z:=0.05
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
```

## Tests

- `test/test_urdf.py`: without a simulator. `base_footprint` is the only root,
  `base_link` is 0.45 m above it, the four wheels touch z = 0, the default model has
  only the terrain camera and the IMU, and every sensor frame exists with and without
  the extra sensors.
- `test/test_sim.launch.py`: in Gazebo on flat ground. The default sensors publish
  with their URDF frames and the extra ones do not publish, the terrain camera sees the ground at z = 0 in `base_footprint`, and the
  robot drives forward and stays upright.
