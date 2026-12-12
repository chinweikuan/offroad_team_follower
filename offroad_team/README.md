# offroad_team

The team the robot follows: a leader and three members walking along the trail, and the
scenario events S1 to S8 (ADR 0012). The core is plain Python without ROS, so that the
2D simulator for residual RL moves the team the same way; a ROS node publishes it and
moves the people's cylinders in Gazebo.

| Part | Use |
|---|---|
| `trail.py` | The trail as a smooth curve: a position from (s, d), the distance along the trail and the offset to its left, and back. The metrics use it to order people along the route |
| `team.py` | One step of 0.1 s for everyone: the leader's speed, members following, passing, sideways drift, the team rule |
| `scenarios.py` | The events, the seed ranges for training and testing |
| `episode.py` | The start layout and one episode from a seed |
| `team_node.py` | The ROS node |
| `launch/team.launch.py` | The node, and a bridge to Gazebo's services for creating and moving entities |

## The node

```bash
ros2 launch offroad_worlds world.launch.py x:=... y:=... yaw:=...   # the robot's start
ros2 launch offroad_team team.launch.py scenario:=S4 seed:=100000
ros2 launch offroad_team team.launch.py gazebo:=false             # no cylinders
```

The node logs where the robot should start for the scenario and seed; until the episode
runner (phase 1b) passes it to the world, set it by hand.

| Topic | Type | Content |
|---|---|---|
| `/team/ground_truth` | `offroad_msgs/PersonArray` | Every 0.1 s: each person's position on the ground (height from the DEM), in odom, and state |
| `/team/event` | `offroad_msgs/TeamEvent` | Latched; whenever the event's status changes |
| `/team/markers` | `visualization_msgs/MarkerArray` | Cylinders for RViz and Foxglove; the leader orange, members blue |

The node steps the episode from `/clock`: every 0.1 s of simulated time one step, several
at once when the simulation runs ahead, so the team's time is the simulated time since
the start. With `wait_for_start:=true`, as `offroad_episode` runs it, the start is the
episode monitor's on `/episode/status`, and the people stand still until then; otherwise
it is the node's first clock message. The robot's position comes from TF (odom ->
base_footprint); until it is known, events of members wait.

With `gazebo:=true` the node spawns one cylinder per person, 0.25 m in radius and 1.7 m
tall, without collision, and moves it every step with Gazebo's `set_pose` service. The
terrain camera sees them. A step's moves are skipped while the previous ones are
pending.

Measured on 2026-12-06 with the world, the terrain map, the detector and the observation
running (S4, testing seed 100000, the robot standing at its start):

- The cylinders matched `/team/ground_truth` to the centimeter, at most one step late.
- In the terrain map, the member 2.8 m ahead of the robot made 6 obstacle cells and
  nothing else did; the member 7.1 m ahead was outside the 12 x 12 m map and the one
  2.5 m behind outside the camera's view, both detected by the detector.
- 23.3 times real time, as ADR 0012 measured with cylinders moved by a test script.
- The robot never moved, so it fell behind everyone and the S4 event was reported as not
  triggered.

## The core in Python

```python
from offroad_worlds.dem import DemTerrain
from offroad_team.episode import make_episode
from offroad_team.trail import Trail

trail = Trail(DemTerrain().trail)
episode = make_episode(trail, 'S4', seed=100_000)
start = episode.robot_start          # where to spawn the robot
while episode.team.moving_time < 240.0:
    episode.step(robot_xy)           # the robot's position, or None
    xy = episode.team.positions()    # everyone, leader first
```

## How the team walks

| | |
|---|---|
| Leader | A base speed per episode from 0.4 to 0.8 m/s, wandering within 10 % of it with a new target every 20 s |
| Members | Each keeps its own gap, drawn per episode from 3 to 8 m, to the nearest person ahead who is not resting; up to 1.0 m/s; stops when nobody is ahead |
| Speed changes | At most 0.5 m/s per second, for everyone |
| Sideways | Drifts within 0.5 m of the trail's center at 0.4 m/s, a new target every 5 to 15 s; never steps into someone, or the robot, alongside |
| Passing | The leader, an overtaking member, or a member coming up on someone resting steps 1.0 m to the side of a slower person within 4 m ahead, at 0.8 m/s, until 1 m past them. With several in the way, the shorter way around all of them |
| The robot | Everyone steps around it the same way, once they would reach it within 4 s or are gaining on it within 0.5 m, if it is within 2.5 m of the trail's center. Only the offset changes: nobody slows down or waits for the robot |
| Repulsion | Pushes apart two people closer than 0.8 m between centers, as a last resort; in the checks below it never acted |
| Team rule | The leader waits when the last member would be more than 30 m behind, braking early so that the span never exceeds it, and walks on below 25 m |
| Warm-up | Nobody moves for the first 5 s (ADR 0013) |
| Route end | The leader stops 5 m before the trail's end |

People are placed by s and d along a smoothed trail line: OpenStreetMap's polyline has
bends of up to 20 degrees at single points, where offsets along its normal would jump.
Smoothing over 3 m on each side moves the line less than 0.5 m.

## Events

| Scenario | Event | Drawn from the seed |
|---|---|---|
| S1, S8 | None (S8 runs on another terrain, phase 4) | |
| S2 | The leader stops | When; 20 to 60 s |
| S3 | The leader walks back on one side, braking to stop at the turning point, then walks on | When; 5 to 15 m; the side |
| S4 | The nearest member behind the robot overtakes it | When; the side; 1.0 to 1.5 m out |
| S5 | The last member rests | When; 30 to 90 s |
| S6 | The nearest member ahead of the robot rests | When; 20 to 60 s |
| S7 | The two nearest members behind the robot overtake, the second 0 to 3 s after the first | When; each one's side and offset |

The window opens 60 to 90 s after the warm-up and closes at 120 s. A member's event
starts at the first moment in the window when someone fits; otherwise the event is
reported as not triggered. An overtake ends 2 m past the person who was just ahead of
the robot when it started, or 1.5 m behind the leader, so the people never follow the
robot.

The robot can never start between the leader and the first member (that gap would need
11.75 m), so it starts with one member ahead and two behind, or two ahead and one behind.
S7 needs two behind and keeps only the first; S6 needs one ahead, which every layout
already has. Members' IDs are shuffled
along the file. Training seeds are 0 to 9 999, testing seeds 100 000 and up; S7 and S8
refuse training seeds.

## Tests

The tests of the core run episodes with a stand-in robot that keeps its start distance
behind the leader, as a follower in the middle of the team would.

- `test/test_trail.py`: a straight line, no jump in offsets at a 30 degree bend, a round
  trip on the real trail, and how far smoothing moves the line.
- `test/test_team.py`: the start layout for 10 seeds in three scenarios, the same seed
  giving the same walk, the warm-up, normal travel (speeds, offsets, gaps, distances),
  the route's end, and the team rule.
- `test/test_robot.py`: nobody walks through a robot standing at its start, for 10
  seeds in S1 to S7, nor into the stand-in (it drives into people itself); the stand-in
  makes nobody step aside in normal travel; a robot off the trail is ignored; nobody
  steps sideways into the robot alongside; members keep 1.5 m behind a robot at their
  pace, wait for one slow a moment, and pass one much slower; the robot's speed with
  repeated positions.
- `test/test_scenarios.py`: the seed split, and each event over 10 seeds: when it starts,
  who it picks, what they do, and that people pass at least 0.85 m apart; events not
  triggered when nobody fits or the robot is unknown.
- `test/test_team_node_launch.py`: the node without a simulator, the test driving
  `/clock`: positions in odom on the DEM's ground, states, nobody moving in the warm-up,
  the same positions as the Python episode after the same number of steps, and the S2
  event on `/team/event`.
- `test/test_team_gazebo_launch.py`: the node in the default world; the cylinders'
  poses in Gazebo follow `/team/ground_truth`.

colcon runs packages' tests in parallel, and other packages start a world of the same
name, so `test/conftest.py` gives this package's tests their own `ROS_DOMAIN_ID` and
`GZ_PARTITION`.

Over 30 testing seeds per scenario, every event triggered with the stand-in robot. The
closest two people came was 0.89 m between centers (S7), 1.0 m in S3, S4 and S6, and
about 3 m in the others; the span from the leader to the last member stayed at or below
29.9 m. People pass a robot 1.1 m to its side between centers, 0.59 m body to body
(half the robot's width and a person's radius less); with a robot standing at its start,
everyone passed it more than 0.5 m away over 10 seeds per scenario (`test_robot.py`).
It was 1.0 m, 0.49 m body to body, until 2026-12-09 (ADR 0012). With the stand-in, people's own steps never brought them closer than 0.24 m:
members do not slow down for the robot, so when it keeps its place just ahead of a
member and brakes, at the route's end, the member comes closer before stopping.

## Limits

- People follow the smoothed trail line, which comes from OpenStreetMap and is not
  checked against the terrain: where the line is off the real path, people walk on the
  sidehill.
- Overtakes, passes and turns are rules, not a model of how people move around each
  other. People step around the robot but never slow down for it, so that the team's
  progress along the trail does not depend on the method.
- The stand-in robot in the tests holds its place in the team; a robot that falls behind
  everyone leaves S4 and S7 nothing to trigger, which the episode reports.
