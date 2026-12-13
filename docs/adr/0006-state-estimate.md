# 0006. True pose as the state estimate

Status: Accepted
Date: 2026-12-04

## Context

The terrain map places point clouds in the odom frame, so it needs the robot's full 3D
pose: position, roll, pitch and yaw. On the real terrain (ADR 0004) the simulation did
not provide it:

- DiffDrive's odometry is planar. On a 13.8 degree slope it reported z = 0 and no tilt,
  and after climbing it still reported z = 0. Point clouds placed with it would be tilted
  by the slope and offset by the climb.
- Gazebo's IMU reported orientation against the pose at spawn. The robot spawns flat on
  the slope (ADR 0005), so the IMU reported 0.6 degrees of tilt instead of 13.8.

A real robot gets roll and pitch from gravity through its IMU's accelerometers, so
those do not drift. Its position, yaw and height are accumulated from leg or wheel
motion and drift over time; real systems correct them with lidar or visual odometry,
SLAM or GNSS, or avoid depending on them.

## Options

### A. The true pose from the simulator

Gazebo's OdometryPublisher reports the model's true 3D pose as odometry. No error at all.

### B. Fuse wheel odometry and the IMU

robot_localization combines DiffDrive's odometry and a gravity-referenced IMU. The
estimate drifts like a real one, but its errors come mostly from the wheeled stand-in:
skid-steer turning (odometry overestimates rotation, ADR 0003) and wheel slip on slopes,
which Go2 does not have. Height would be integrated and accumulate error. Much more work
and tuning.

## Decision

Use A. The task depends only on relative measurements and local information: the
beacon gives the leader's range and bearing from the robot, the camera gives team
members relative to the robot, and the terrain map covers 12 x 12 m around the robot and
forgets cells after 10 s. None of these needs an accurate global position or yaw. In
roll and pitch, A matches a real robot, which gets them from gravity. In position, yaw
and height, A is better than a real robot: their drift is left out. Because the system
does not depend on them, leaving the drift out should matter little, and B's drift would
mostly reflect the stand-in, not Go2.

## Consequences

- OdometryPublisher publishes /odom and odom -> base_footprint in 3D. The odom frame is
  the world frame, so maps can be checked against the true terrain: the terrain map
  matches the DEM with a median error of 1.3 cm.
- The IMU reports orientation against the world (ENU), as a real IMU does against
  gravity.
- DiffDrive's odometry stays available on /wheel_odom for option B or for adding drift
  later.
- Design rule: the student policy and the baseline may use only what a real robot can
  get reliably: gravity-referenced roll and pitch, short-term relative motion, and
  relative measurements of people and the beacon. They must not use global positions,
  such as the trail's map coordinates. The privileged teacher may.
- "Should matter little" is an assumption. Whether the comparison of methods holds
  under realistic drift (external validity) is to be checked later, for example by
  adding drift to the pose and re-running part of the evaluation.

## Note (2026-12-09)

The terrain map no longer forgets cells after 10 s; it keeps them until they leave the
map, 6 m from the robot (ADR 0016). Old cells would be misplaced by a real robot's drift,
so this rests on the true pose; with drift, the map would need an age limit again.

## Note (2026-12-13)

DiffDrive is gone (ADR 0020), and with it the wheel odometry on /wheel_odom that option B
could have used. The state estimate is unchanged. Drift for the external validity check
would be added to the true pose directly.
