# offroad_follower

The rule program that the baseline and the privileged teacher share (ADR 0011): the
behavior rules of the requirements (section 4) in their priority order. The design is in
[ADR 0018](../docs/adr/0018-rule-program.md). Its core is plain Python without ROS; a node
(`follower`) feeds it and hands its plan to Nav2's controller (offroad_control).

Every step, the program takes a `View` (the robot, the path, the leader, the members)
and returns a `Plan`: how far along the path to go, how fast at most, how far to its
side, and why. The teacher and the baseline build the view from different inputs; the
program does not know which one it has.

| | Path | People | The leader's mode |
|---|---|---|---|
| Teacher | The trail | Everyone, true velocities | From the script's state |
| Baseline | Breadcrumbs: where the leader walked | Detected or remembered, differenced velocities | Judged with hysteresis |

| Part | Use |
|---|---|
| `path.py` | `Breadcrumbs`, the leader's path, with the trail's interface (s along, d to the left) |
| `view.py` | `View` and `PersonView`, the input |
| `leader_mode.py` | Follow, stop or wait: from the script, or judged from the leader's velocity |
| `plan.py` | `Plan`, the output, with the reasons of every rule that changed it |
| `rules.py` | `RuleProgram`: the leader's mode, then the constraints; team position |
| `constraints.py` | Not blocking (and yielding), passing a resting member, not passing between two people, the safety distance |
| `tracks.py` | Velocities from positions over 1 s, as the metrics compute them |
| `baseline.py` | The baseline's View: the first path, memory of people out of sight, judging rest |
| `route.py` | The plan as a route of poses for the controller |
| `follower` (`follower_node.py`) | The ROS node: truth or baseline inputs, publishes the route (the student's labels, ADR 0025), the speed limit and the decision (`offroad_msgs/Plan`, recorded for analysis) |

## The baseline's inputs

ADR 0018, note of 2026-12-12 (phase 2.d), has the reasons and the measurements.

- **The leader** from the beacon, exact (ADR 0009); the path is the breadcrumbs they
  leave, 1 m apart. Before they walk, it runs through everyone seen, in order, as the
  team starts in single file.
- **People** from the detector, placed in odom with the robot's pose in TF at the
  detections' time. Out of sight, they are remembered for `memory_time` (30 s): someone
  walking when last seen is carried along the path at the team's pace, someone standing
  stays. With 0 s they are forgotten at once.
- **Resting**: standing for 3 s while the one they would follow, the nearest ahead not
  resting (the leader, a member or the robot), walks away from them; until they walk
  again.

## The rules

The leader's mode gives a target and a speed:

| Mode | The robot |
|---|---|
| Follow | Settles 15 m behind the leader along the path, never closer than 10 m |
| Stop | Stands; from farther than 20 m, closes to 20 m first |
| Wait | Stands; backs straight along the path to stay 1.6 m from a leader walking back |

Then, from the lowest priority to the highest (section 4.1):

1. **Team position.** Someone behind gaining on the robot moves the set point toward
   10 m, so the robot keeps ahead of them: the nearer they are and the faster they
   gain, the farther, all the way at 0.15 m/s. Someone walking within 3 m behind is held
   back by it: from 10 m of the leader on, it keeps the leader's pace for them. Only
   while following, and never closer than 10 m to the leader.
2. **Not blocking**, with the test the metrics use (`offroad_metrics.social.blocks`):
   for the leader walking on and members heading toward the leader, the robot slows to
   half its speed or stops. If it blocks them even standing, it yields to someone coming
   from behind (cuts over to 2.1 m beside their line, at 0.3 m/s, until they are 2 m
   past) and stands for someone coming from ahead. It does not cut over for someone
   already within 2 m, body to body: they are stepping around it; someone there more
   than 0.8 m to its side and walking on, alongside it or behind and 0.3 m/s faster than
   it, is passing it, and it stands until they are by.
3. **Passing a resting member** on the path within 8 m ahead, nobody else within 3 m of
   them: 2.5 m beside their line (2.0 m body to body), at 0.5 m/s, until 2 m past; from
   5 m behind them, backing up to there first. Someone walking up behind goes first. Not
   the leader, and not people walking: the robot never overtakes them.
4. **Not passing between** two people closer than 3 m: the target stops 2.2 m short of a
   pair whose line crosses the path.
5. **Safety distance**: closing on anyone along the route, the robot slows, and stops
   1.6 m from them, body to body.

## Tests

- `test/test_path.py`: the straight start, a U-shaped bend measured along the path, a
  leader walking back beside the path and on again, a leader stepping aside and turning
  back, sideways drift that still extends it, new ground, cutting the path, past the far
  end.
- `test/test_tracks.py`: the velocity over the window, zero at first, forgotten out of
  sight.
- `test/test_route.py`: from the robot to the target, blending to the offset, backing up
  facing forward, no route to stand still.
- `test/test_baseline.py`: the first path through the team; people out of sight carried
  at the team's pace or standing, forgotten, left out behind the path, seen again; the
  team's pace smooth; a velocity across a gap; resting, and not for members queueing, a
  leader walking back or a robot standing.
- `test/test_leader_mode.py`: the script's states; judging: starting stopped, following
  at once, stopping after a second, no flicker between the thresholds, walking back.
- `test/test_rules.py`: following, catching up, not backing up to follow, stopping,
  closing to 20 m, waiting and backing away from a leader walking back (not into someone
  behind), the baseline starting stopped; slowing near someone and stopping 1.5 m away,
  moving away unlimited; not passing between a pair, passing a pair on one side or far
  apart; slowing to let a member cut across, yielding to someone from behind and
  returning, the side to yield to, standing for someone from ahead, a member not heading
  toward the leader, not cutting over for someone close behind, standing for someone
  passing beside (alongside, or behind and faster) and not keeping ahead of them, also
  while yielding; keeping ahead of someone closing in, the more the faster, keeping the
  leader's pace for someone held close behind, not closer than 10 m, not for someone
  resting, slower or far; passing a
  resting member and returning, on the side away from them, while closing in on a
  stopped leader, after someone coming from behind, backing up for room, not beside
  others, far aside or far ahead, never the leader; safety before the distance to the
  leader.
