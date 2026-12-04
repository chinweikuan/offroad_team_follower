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

| Topic | Frame |
|---|---|
| `/camera/image`, `/camera/depth_image`, `/camera/camera_info` | `camera_color_optical_frame` |
| `/terrain_camera/points` | `terrain_camera_link` (x forward) |
| `/lidar/scan/points` | `lidar_link` |
| `/imu/data` | `imu_link` |

The sensor set is ported unchanged from ros2_offroad_follower. The observation ADR
(phase 0.7) decides the final one.

## Try it

```bash
gz sim -s -r --headless-rendering src/offroad_team_follower/offroad_description/test/worlds/flat.sdf &
ros2 launch offroad_description spawn.launch.py z:=0.05
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
```

## Tests

- `test/test_urdf.py`: without a simulator. `base_footprint` is the only root,
  `base_link` is 0.45 m above it, the four wheels touch z = 0, and every sensor
  frame exists.
- `test/test_sim.launch.py`: in Gazebo on flat ground. Every sensor publishes with its
  URDF frame, the terrain camera sees the ground at z = 0 in `base_footprint`, and the
  robot drives forward and stays upright.
