# offroad_perception

People perception for the follower: a geometric detector with a noise model
([ADR 0009](../docs/adr/0009-people-perception.md)). Instead of rendering a camera and a
lidar and running a detector on them, it decides from the true positions which people a
sensor could see.

| Zone | Range | Field of view | Stands for |
|---|---|---|---|
| Near | 0 to 3 m | 360 degrees | Lidar clustering |
| Far | 3 to 20 m | 120 degrees, ahead | The Go2's front camera with a person detector |

A person in a zone is detected when at least one of three points on them (0.2, 0.9 and
1.6 m above the ground) has a clear line of sight from the camera: the terrain is below
the line everywhere in between (sampled every 0.2 m), and the line does not pass through
another person's cylinder (0.25 m radius, 1.7 m tall) first. Checking each line, rather
than whether two people's angular extents overlap as ADR 0009 first described, also
accounts for height: someone standing lower hides only part of a person behind them.
Distances and the field of view are horizontal. The terrain is the true one, from
`offroad_worlds`, because occlusion is physical.

| Part | Use |
|---|---|
| `offroad_perception/detector.py` | The detector, without ROS |
| `people_detector` (`detector_node.py`) | Reads `/team/ground_truth` and TF, publishes `/team/detections` at 10 Hz |
| `config/people_detector.yaml` | Parameters, with noise off |

Detections are relative to the robot (x forward, y left, horizontal), with each person's
true ID, stamped with the time of the robot's pose they were computed from: place them
in the world with the pose in TF at that time, not the latest (2026-12-12; a robot
turning at 0.36 rad/s put someone 4.8 m away 0.27 m off). Noise parameters: `far_range_error` (a fraction of the range),
`far_bearing_error`, `near_position_error`, `miss_rate` and `delay_steps`; all 0 by
default, for the robustness experiments.

```bash
ros2 launch offroad_worlds world.launch.py
ros2 launch offroad_perception people_detector.launch.py   # same terrain as the world
ros2 launch offroad_team team.launch.py                     # publishes /team/ground_truth
```

## Tests

- `test/test_detector.py`: the zones and their edges, the frame change with the robot's
  heading, terrain occlusion (a high ridge hides a person, a low one only their feet, an
  even slope nobody, a crest hides someone beyond it), people hiding people, the noise
  statistics and parameter checks.
- `test/test_detector_node.py`: the node with static transforms on the real terrain
  reports what the library computes for the same inputs, in the robot's frame.

## Limits

- Ideal: no missed or false detections unless noise is turned on.
- Tracking is perfect: IDs never switch, even after occlusion.
- Near-zone detections stand for lidar clusters, which do not tell who a person is; the
  ID is assumed to carry over from the camera.
- Both zones measure from the front camera; the Go2's lidar sits about 0.17 m behind it.
- People are upright cylinders, and nothing else in the world hides them (no trees).
- The DEM is interpolated bilinearly, while Gazebo's mesh interpolates linearly between
  its vertices, so ground heights differ by a few centimeters.
