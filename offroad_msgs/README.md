# offroad_msgs

Messages of the team follower.

| Message | Topic | Use |
|---|---|---|
| `PersonArray` (of `Person`) | `/team/ground_truth` | True positions of all people and what each is doing, from the team script (ADR 0012). Privileged |
| `TeamEvent` | `/team/event` | The scenario's event: whether and when it happened, and to whom. Latched |
| `PersonDetectionArray` (of `PersonDetection`) | `/team/detections` | People the robot detects, relative to the robot (ADR 0009) |
| `Observation` (with `MemberObservation`) | `/observation` | What the student policy sees at one time step (ADR 0010) |
| `EpisodeStatus` | `/episode/status` | Whether the episode is waiting, running or ended, when it started and why it ended (ADR 0013). Latched |
| `SafetyFilter` | `/safety/filter` | The method's command, the command sent to the robot, and why they differ (ADR 0014) |
