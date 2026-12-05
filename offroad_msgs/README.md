# offroad_msgs

Messages of the team follower.

| Message | Topic | Use |
|---|---|---|
| `PersonArray` (of `Person`) | `/team/ground_truth` | True positions of all people, from the simulation. Privileged |
| `PersonDetectionArray` (of `PersonDetection`) | `/team/detections` | People the robot detects, relative to the robot (ADR 0009) |
