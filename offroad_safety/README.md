# offroad_safety

The shared safety filter (ADR 0014). Every method publishes its command on
`/cmd_vel_raw`; the filter slows or stops it and publishes what the robot gets on
`/cmd_vel`.

```bash
ros2 launch offroad_safety safety_filter.launch.py
```

| Part | Use |
|---|---|
| `safety_filter.py` | The filter and the body-to-body distance, without ROS |
| `filter_node.py` | `safety_filter`: the node, with the watchdog |
| `config/safety_filter.yaml` | Its parameters |
| `launch/safety_filter.launch.py` | The node |

## How it works

The command is held for 1 s along its arc, and the robot's footprint (0.7 x 0.52 m) is
checked every 0.1 s:

| Hit | When |
|---|---|
| Terrain | A lethal cell of the observation's terrain-only costmap is under the footprint, other than the cells under it now, so the robot can always move out of them |
| People | The robot comes within 0.5 m of a person in the near zone, body to body, while closing on them faster than 0.05 m/s with the person held where they are |

If the command hits, its linear velocity is lowered to the highest of itself, multiples
of 0.1 m/s below it, and zero, that does not hit; the angular velocity is kept. If turning
in place hits too, the robot stops. The cause is that of the earliest hit: people when it
is a person, or a costmap cell within 1 m of any detected person; otherwise terrain.

Distances to people are body to body: from the edge of the footprint to the surface of
the person's cylinder (0.25 m radius), negative when they overlap. `body_gap` computes
it, for the filter and for the metrics.

## Inputs and outputs

| Topic | |
|---|---|
| `/cmd_vel_raw` (in) | The method's command |
| `/odom` (in) | The robot's true pose (ADR 0006) |
| `/observation_costmap/costmap_raw` (in) | The terrain-only costmap (offroad_observation) |
| `/team/detections` (in) | The people the robot detects, in both zones |
| `/cmd_vel` (out) | The command the robot gets |
| `/safety/filter` (out) | Both commands and the cause (`offroad_msgs/SafetyFilter`) |

Each command is filtered when it arrives. A watchdog sends zero every 0.1 s of simulated
time once no command has come for 0.5 s, since Gazebo's drive keeps the last command it
received; zero is also sent while the pose, the costmap or the detections have not
arrived. Both are causes of their own (`NO_COMMAND`, `NOT_READY`), not interventions.

## Tests

- `test/test_safety_filter.py`: the body-to-body distance and the arc; free ground; a
  step ahead slows the robot and it stops before it; a step behind does not matter;
  reversing toward a step; turning away keeps the angular velocity; turning in place into
  a rock or a person stops; lethal cells underneath can be driven out of; a person ahead
  stops the robot 0.5 m away; a person beside the path, moving away from a close person
  and a person walking up to a stopped robot are not hits; far-zone people are left to
  the costmap; a costmap hit near a person counts as people; the earliest hit gives the
  cause; the pose is used at any heading.
- `test/test_filter_launch.py`: the node without a simulator: a command before the inputs
  is stopped, then passed on free ground, slowed for a step, stopped for a person, and
  the watchdog stops the robot within 0.6 s of the last command.

Filtering one command takes 0.1 ms when it passes and up to 1 ms when every lower speed
has to be checked (measured on the development machine).

End-to-end runs with the `forward` method are in offroad_episode's README.
