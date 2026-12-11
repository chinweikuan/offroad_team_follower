# 0018. Rule program: the leader's path, Nav2's controller, rules in priority order

Status: Accepted
Date: 2026-12-10

## Context

The baseline and the privileged teacher run one rule program with different inputs
(ADR 0011). It implements the behavior rules (requirements, section 4.2) in their
priority order (section 4.1: safety distance, not blocking, team position, distance to
the leader) and sends velocity commands through the safety filter (ADR 0008, ADR 0014).
ADR 0011 left open how: what the robot follows, which parts of Nav2 it uses, how the
rules combine, what the teacher's intent is, and how the teacher runs beside a student
for DAgger. Building the teacher also needs its perfect terrain map in a form the
costmap can read.

Two constraints shape the answers:

- The baseline and the student may use only what a real robot gets reliably: the
  beacon's range and bearing to the leader, short-term relative motion, and people
  relative to the robot. Not global positions such as the trail's map coordinates
  (ADR 0006). The teacher may.
- The metrics measure the distance to the leader along the trail (ADR 0017). On a bend,
  the straight-line distance is shorter than the team's real spread: on a U-shaped bend
  the leader can be 15 m away in a straight line and much farther along the trail.

## Options and decisions

### What the robot follows

- **A. The leader's path (breadcrumbs).** Every 0.1 s, the leader's position from the
  beacon is placed in the odom frame with the robot's own motion and appended to a path
  of where the leader walked. The path is kept from a few meters behind the robot to the
  leader, about 20 to 40 m, or 30 to 60 s at the leader's pace. The robot follows it,
  and its length from the robot to the leader is the distance along the trail. It needs
  only short-term relative motion, over which a real robot's drift is small, the same
  argument as for the terrain map (ADR 0016).
- **B. Straight toward the leader**, with a goal on the line to them and a planner
  around costly terrain. Simplest, but it cuts bends, can leave the trail for steep
  ground, and measures the straight-line distance.
- **C. The trail map for the baseline too.** Breaks ADR 0006, and the gap between the
  baseline and the teacher would no longer be only missing information.

**A.** The teacher follows the true trail and measures along it, as the metrics do.
Where the leader walks back over the path, the path does not grow: a new position that
projects onto the existing path within about 1 m of it is not appended, so the leader's
place is that projection. The robot waits during backtracking anyway (rule 4.2).

### Which parts of Nav2

Nav2 has three servers in a usual setup: the planner (a path from a start to a goal on
the costmap), the controller (velocity commands along a given path, RPP or MPPI as
plugins) and the BT navigator (a behavior tree that calls the planner and the
controller, replans, and runs recoveries such as spinning, backing up and clearing the
costmap).

- **A. All three**, with goals from the rule program. The planner's path need not follow
  the leader's, which throws away the first decision. Goals change every 0.1 s, so the
  path is replanned and jumps, which hurts smoothness. The recoveries move the robot when
  the rules want it still.
- **B. The controller only.** The rule program sends the leader's path, cut at its
  target, with `FollowPath`, and a speed limit on the controller's `speed_limit` topic.
  To stop, the target is the robot's own place. The controller follows the costmap: MPPI
  steers around costly cells, RPP slows and stops before a collision.
- **C. No Nav2**, pure pursuit as the `trail` test method does. Simplest, but blind to the
  costmap, and the teacher's smoothness and avoidance would rest on code written here.

**B.** The rule program is the navigator, and the path already exists. RPP or MPPI is
chosen by the smoothness metrics (ADR 0011), in phase 2.c. C stays the fallback if
tuning Nav2 stalls.

### How the rules combine

- **A. One state machine** (follow, stop, wait, yield, back away). Easy to read, but
  situations combine: the leader stops while a member walks up from behind. That needs
  combined states or an order of transitions that hides the priorities.
- **B. Two layers.** A state machine for the leader's mode, then constraints in the
  priority order of section 4.1.
- **C. A cost function** over candidate targets, with a weight per rule. Flexible, but
  the weights do not explain why the robot stopped, which is why ADR 0011 chose rules.

**B.** The first layer looks only at the leader and has three exclusive modes, each
giving a target on the path and a speed limit:

| Mode | When | Target |
|---|---|---|
| Follow | The leader walks on | 15 m behind the leader along the path, the middle of 10 to 20 m |
| Stop | The leader has stopped | The robot's place if within 20 m of the leader, else 20 m behind them |
| Wait | The leader walks back toward the robot | The robot's place; backing away along the path to keep 1.5 m from the leader |

The second layer applies the constraints from the lowest priority to the highest, so a
higher one has the last word:

1. Team position: someone stays behind the robot, resting people included.
2. Not blocking: when the robot, predicted 3 s ahead, would block someone it must make
   way for (section 4.3, ADR 0017), it slows, stops or steps aside.
3. Not passing between two people closer than 3 m: the target does not cross the line
   between them.
4. Safety distance: within 1.5 m of anyone it stops; a member walking up who is not
   heading toward the leader makes it back away.

Most constraints only tighten the output: a target pulled back, a lower speed limit.
Two move the robot on their own and are marked as such: stepping aside to yield (the
path is shifted sideways to 1.5 m from the member) and backing away.

The baseline judges the leader's mode from the beacon with hysteresis, so that the mode
does not flicker: first values, tuned on episodes in phase 2.d, are stopped after 1 s
under 0.1 m/s, walking again above 0.2 m/s, and walking back when the distance along the
path shrinks faster than 0.1 m/s for 1 s.

### The teacher's intent

A principle first: the student imitates the teacher's commands, so the teacher should
see more clearly, not further into the future. A teacher that slows because it knows
the leader will stop in 3 s gives a label the student cannot learn: it sees the leader
still walking, and the same observation maps to slowing in some episodes and not in
others.

- **A. The script's future positions.** The best prediction, but it foretells what the
  seed decides at random: when the leader stops, when a member starts overtaking. It
  also means running a copy of the script, which reacts to the robot, inside the
  teacher.
- **B. The script's present state and true velocity.** The teacher reads each person's
  state (walking, stopped, backtracking, waiting, resting, overtaking) instead of
  judging it, so it has no hysteresis delay, and predicts with true velocities at
  constant velocity over 3 s, as section 4.3 defines blocking.
- **C. No intent**: true positions, otherwise as the baseline. The smallest step, but
  against ADR 0011, and the gap to the baseline shrinks.

**B.** The teacher differs from the baseline in seeing everyone, knowing states without
delay or mistakes, and exact velocities. All of these a student can in principle infer
from history, only later or less precisely, as ADR 0011 says it must. `Person.msg` gets a
velocity, which the script already has.

### Shadow mode for DAgger

From its second round, DAgger lets the student drive while the teacher computes what it
would do, recorded but not sent. Nav2's controller keeps state (the path, MPPI's last
solution), so the teacher runs all the time (ADR 0011).

- **A. Prepare it now, without DAgger.** The teacher's node and its own controller
  server run in a `teacher` namespace with its own costmap, its output topic is a
  parameter (`/cmd_vel_raw` to drive, `/teacher/cmd_vel` to shadow), and the recorder
  stores the teacher's command. About half a day.
- **B. Leave it to phase 3.** Phase 2 stays smaller, but the teacher may assume fixed
  topics, one controller server or the baseline's costmap, and changing it then would
  change a measured method and mean measuring again.

**A.** It is checked by running the teacher in shadow beside the `trail` test method:
every row must have a teacher command, and the commands must make sense. That also tests
early that the teacher answers in any state (ADR 0011): `trail` ignores the team and
drives into states the teacher itself would never reach.

### The teacher's perfect terrain map

- **A. The same grid map, from the DEM.** A node publishes, every 0.1 s, the 12 x 12 m
  around the robot computed from the DEM, with the layers the costmap layer reads
  (`elevation`, `slope`, `step`, `obstacle`) at the terrain map's 0.15 m cells, on
  `/teacher/terrain/grid_map`. The teacher's costmap uses the same `TerrainCostmapLayer`
  with the same thresholds (35 degrees, 0.15 m).
- **B. One static costmap of the whole map**, computed from the DEM before the episode
  and loaded with Nav2's static layer. Least work, but the costs come from other code,
  whose thresholds and slope computation would have to be kept in line by hand.

**A.** The two costmaps then differ only in complete and exact data against partial,
occluded data, the difference ADR 0011 means to measure. Slope and step must be computed
as `offroad_terrain` computes them (the same neighbors, the same cell size); otherwise
the gap mixes in a difference of algorithm. This is checked against the map from point
clouds, as the terrain accuracy test checks the map against the DEM.

The `obstacle` layer holds every person, from their true position, with the radius of
their cylinder (0.25 m). The baseline's costmap marks the people its camera sees, so
both treat people the same way, and the teacher sees all of them. Without it, the
teacher's controller would drive toward people and only the rules would stop it.

## Consequences

- The rule program's core is plain Python without ROS (phase 2.b), with unit tests on
  hand-made situations, as `offroad_team` and `offroad_metrics` are.
- The teacher and the baseline differ in their inputs only:

  | | Leader | Path | People | Leader's mode | Terrain |
  |---|---|---|---|---|---|
  | Teacher | True | The trail | All, true velocities | The script's state | From the DEM, all people |
  | Baseline | Beacon | Breadcrumbs | Detected, differenced velocities | Judged with hysteresis | Its own terrain map |

- The baseline sees people behind it only within 3 m (ADR 0009). To keep someone behind
  it (team position), it has to remember people who left its view, with their last known
  place. How long such a memory holds is decided in phase 2.d.
- Two controller servers run in teacher episodes with shadow mode, each with a costmap.
  The real-time factor is to be checked.
- MPPI's warm start in shadow mode follows its own commands, not the ones that drove
  the robot. The teacher's labels may differ slightly from what it would do driving.
  Phase 3 checks whether this matters.
- Writing the rules will expose gaps and conflicts in section 4 (ADR 0011). They are
  fixed in the requirements, and the teacher and the baseline change together.
- The numbers here (15 m, the hysteresis, 1 m to the path) are first values, tuned on
  episodes and recorded where they change.

## Implementation note (2026-12-10)

Phase 2.b built the core (`offroad_follower`) and settled what the decisions above left
open, or got wrong:

- **Breadcrumbs.** A leader within 2.5 m of the path, not 1 m, is on it: walking back,
  the leader steps 1 m to the side of the trail's center to pass people (the team
  script's PASS_OFFSET), and the path may have been laid 0.5 m to the other side. The
  path grows only from a leader ahead of its far end along its last segment. Before the
  leader has walked, it is the straight line from the robot to the leader.
- **Walking back** is judged from the leader's own progress along the path, not from the
  distance to the robot, which also shrinks when the robot drives on.
- **Team position.** Members follow the nearest person ahead of them, not the robot
  (ADR 0012), so the one behind the robot closes in and steps around it whenever the
  robot is farther behind the person ahead than that member's own gap. While following,
  someone behind who is not resting and gains on the robot, within 8 m, moves the set
  point from 15 m toward 10 m, all the way at 2 m. Of three options (do nothing, this,
  or overtake the last member to put them behind again) this keeps the robot ahead
  without overtaking anyone. Section 4.1 ranks team position above the distance to the
  leader, but the set point stays within 10 to 20 m: closer, the robot would crowd the
  people ahead. Recorded in the requirements (section 4.1).
- **Yielding.** People step around the robot only when it is within 1.2 m of their line
  (ADR 0012), 0.59 m body to body. To give someone 1.5 m (section 4.3), the robot moves
  its path 2.1 m to the side of their line, away from them, toward the path's center when
  they are right behind it, cutting over forward at 0.3 m/s, as a skid-steer robot must,
  until they are 2 m past or stop. Only for someone coming from behind: for a member
  coming from ahead it stands and lets them walk around (rule 4.2 allows it for a member
  not heading toward the leader), and from a leader walking back it backs straight along
  the path to 1.6 m body to body. Backing and turning at once only near the leader would
  be harder to predict, and members may be behind.
- **Safety distance** is kept at 1.6 m body to body, 0.1 m above the rule, with the speed
  limited to 0.5 m/s per meter beyond it while closing on someone.

## Implementation note (2026-12-11)

Phase 2.c connected the rule program to Nav2's controller (`offroad_control`,
`offroad_follower`'s node) and chose the controller:

- **Simulated time.** `controller_server` runs its loop on wall-clock time, and episodes
  run about 17 times faster than real time. `offroad_control` calls the controller plugin
  itself, every 0.05 s of simulated time, with its own local costmap. Ticks come late
  when the computation falls behind the simulation: about 6 % of them with RPP, 12 % with
  MPPI.
- **The route lies at the robot's height.** The controllers transform it into the
  robot's frame, which tilts on slopes; at height 0, 5.6 m above the robot, its points
  came out meters behind it and RPP drove backward.
- **RPP, not MPPI.** On the 21 episodes of S1 to S7, MPPI with the documented defaults
  was the smoother (RMS jerk 0.28 against 0.55 m/s^3, steering reversals 0.05 against
  0.24 a minute), but kept near 0.6 m/s under a limit of 1 m/s and fell behind: in range
  0.47 of the time against 0.87, someone behind 0.27 against 0.76, correct stops 1 of 7
  against 6 of 7. Its sampling noise `vx_std` at 0.2 explores too little to reach its top
  speed (navigation2#4970). At 0.4 it kept up better (in range 0.77, correct stops 6 of
  7), but lost its smoothness (RMS jerk 0.53, reversals 0.96 a minute), and still trailed
  RPP on most task metrics. Small noise is smooth but slow, large noise fast but jittery.
  MPPI's strengths, finding its own way around obstacles and weighing many objectives,
  are the rule program's job here; the controller only has to hold the route and speed
  it is given, which RPP does exactly and at half the computation.
- **Where RPP's jerk came from.** The robot's own jerk follows its command's (correlation
  0.65 over episodes; not the slope's changes, -0.3). With a steady command it is 0.20, the
  floor of terrain and contact. Half of the squared jerk is in the worst 2 % of rows, and
  62 % of those follow a jump of the rule program's speed limit (recorded since: the
  recorder's `speed_limit`), from the team position set point, yielding, slowing near
  people and mode changes.
- **Acceleration and jerk limits in the controller node.** Limiting the acceleration
  alone (1 m/s^2) hardly helped (0.53): a jump becomes a ramp, but the acceleration still
  steps at its start and end. Smoothing the leader's pace in the rule program did not help
  either (0.53) and was dropped. A jerk limit makes jumps S-curves: at 4 m/s^3 it seldom
  binds (0.52); at 2 m/s^3 it took RMS jerk from 0.53 to 0.40, better in 20 episodes of
  21. A stop from 1 m/s takes about 1.4 s.
- **Run-to-run variation.** The same configuration run twice gave RMS jerk 0.55 and 0.53,
  in range 0.87 and 0.84, but blocking 6.9 and 5.5 s per episode (2.2 and 1.0 events).
  With the jerk limit blocking was 8.7 s, one more of 7 stops was missed and RPP reported
  6 collisions ahead (2 in the repeat); with the limit at 4 m/s^3, which changed little
  else, blocking was 8.0 s. These differences lie mostly within that variation, though a
  slower response to yield may add to it. Phase 2.f needs more seeds, or repeated runs,
  before it sets thresholds on blocking and stops.
