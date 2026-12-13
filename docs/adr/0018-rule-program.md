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

## Implementation note (2026-12-11): team position and resting members

The 2.c episodes left S4, S6 and seed 100003 with poor numbers. Each had its own cause:

- **S6: the robot waited behind a member resting ahead** for the whole rest, 20 to 60 s,
  while the others walked around it: in range 0.38, someone behind 0.31. The
  requirements did not say what to do. It now passes them (rule 4.2, new row): a member
  resting on the path within 8 m ahead, with nobody else within 3 m of them, 2.5 m
  beside their line (2.0 m body to body), at 0.5 m/s at most, until 2 m past; once past,
  they are behind it. Never the leader. Three things were learned on the way:
  - At 2.1 m beside them, yielding's distance, the safety distance stops the robot
    alongside them, 1.6 m body to body; hence 2.5 m.
  - The safety distance predicted the robot moving straight along the path, so it held
    the robot behind them as it turned out. It now predicts along the route, which
    blends to the plan's offset over 2 m (`route.py`).
  - From 1.6 m, or 3.5 m, behind them the robot still came too close as it turned out,
    and stopped. It now waits 5 m behind them and, from closer, backs up to there first.
    It also passes while closing in on a stopped leader, who may be waiting for the one
    resting, and lets someone walking up within 5 m behind go first.
- **S4 and S7: after an overtake, nobody is behind.** The only member behind the robot
  overtakes it, as the scenario has them do. The robot does not pass people walking to
  put them behind it again: on a narrow trail a loaded robot overtaking walkers is
  riskier and less natural than passing someone resting, and a looser team in the field
  may leave it at the back for its own reasons. The metric excuses that time instead
  (ADR 0017, note of 2026-12-11); the requirements now say why someone behind is wanted.
- **Seed 100003: a member walking 2 m behind the robot counted as blocked**, up to 32 s
  an episode, from noise in velocities over 0.5 s. The rule program's velocities are now
  over 1 s, as the metrics' (ADR 0017).
- **Not cutting over for someone close behind.** Yielding to a member already 1 m behind
  turned the robot into them: 0.59 m body to body. Within 2 m it no longer cuts over.
  Standing still instead made the robot stop in front of a member walking behind it and
  start again, 39 s of blocking; it now keeps its plan: standing, they walk around it;
  driving on, it drives on.

Over the 21 episodes of S1 to S7, against the last batch of 2.c under the same metrics:

| | 2.c | Now | Better / worse |
|---|---|---|---|
| In range | 0.862 | 0.874 | 6 / 4 |
| Someone behind (excused) | 0.860 | 0.956 | 3 / 1 |
| Correct stops | 5 / 7 | 6 / 7 | 1 / 0 |
| Robot-caused minimum gap | 1.77 m | 1.91 m | 16 / 5 |
| Robot-caused time within 1.5 m | 0.26 s | 0.06 s | 2 / 1 |
| Stuck | 0.19 | 0 | 4 / 0 |
| RMS jerk | 0.40 | 0.41 | 14 / 7 |
| Blocking | 2.6 s | 7.0 s | 5 / 13 |

S6 rose to 0.91 and 0.89 in range in two seeds of three; in the third the rest ended as
the robot drew alongside. Left for the next round:

- **Blocking rose**, in four episodes by 15 to 40 s. In S2, seed 100003, the member who
  walked 2 m behind the robot now settles 1.5 m behind it (0.9 m body to body) after the
  leader's stop, at their own gap to the person ahead and the robot's speed: never held
  up, but close enough that any difference in speed predicts them within 1 m. The robot
  has room ahead of it (3.8 m to the next member) and could move up. S6 and S7's rises
  are not yet looked into.
- In S7, seed 100001, after both overtakes the robot stays behind a member walking ahead
  of it, out of range (0.41); in seed 100003 the robot came within 0.63 m of someone,
  robot-caused.

## Implementation note (2026-12-12): blocking

The blocking left open on 2026-12-11 came from the team script: members ignored the
robot in keeping their gap and walked 0.5 to 1 m behind it, body to body, never held up
but always predicted within 1 m. They now keep 1.5 m from it (ADR 0012, note of
2026-12-12). Two changes here go with it:

- **Slowing for someone passing beside.** Keeping its plan for someone close behind (note
  of 2026-12-11), the robot also kept ahead of an overtaking member at their speed, side
  by side 0.44 m apart (S7). Someone within 2 m, body to body, more than 0.8 m to the
  side of the robot's line and walking on is passing it: the robot slows to 0.3 m/s, and
  team position does not speed it up for them. 0.8 m lies between people's drift of
  0.5 m and their 1.1 m beside the robot to pass; at 0.5 m a member drifting behind the
  robot counted as passing, the robot slowed, and they walked around it.
- People passing at 1.1 m beside the robot are 0.59 m from it, body to body. The robot
  driving on at 0.3 m/s then counts as approaching them: robot-caused minima of 0.53 and
  0.62 m in S7 and S4, seed 100002 and 100003, against 0.66 m before, all above the 0.5 m
  threshold, and up to 2.5 s within 1.5 m.

Over the 21 episodes of S1 to S7, against the same rule program on the same start
(ADR 0013, note of 2026-12-12), whose two runs are given for the variation:

| | Before, twice | Now | Better / worse |
|---|---|---|---|
| Blocking | 6.5, 7.4 s | 1.2 s | 17 / 1 |
| In range | 0.874, 0.874 | 0.869 | 4 / 5 |
| Someone behind (excused) | 0.956, 0.956 | 0.957 | 3 / 0 |
| Correct stops | 6 / 8, 6 / 8 | 6 / 8 | 0 / 0 |
| RMS jerk | 0.443, 0.446 | 0.431 | 11 / 10 |
| Robot-caused time within 1.5 m | 0.06, 0.06 s | 0.24 s | 0 / 3 |

Left: S7, seed 100001, after both overtakes the robot stays behind a member walking ahead
of it, out of range (0.42), as in S4 (note of 2026-12-11).

## Implementation note (2026-12-12): the baseline's inputs (phase 2.d)

The baseline builds its View from the beacon (the leader's position), the detector
(people within 3 m all around and 3 to 20 m ahead, occluded by people and terrain, with
their IDs) and its own pose (`baseline.py`; the follower node's `inputs:=baseline`, the
methods `baseline_rpp` and `baseline_mppi`). Its first episodes exposed faults in the
inputs, which were bugs, and in the shared rule program, which the teacher had hidden.
The baseline was fixed until no failure in a full run came from a bug; what still
separates it from the teacher is listed below as limits.

**Memory.** People out of sight are remembered for 30 s. Most are hidden behind someone
ahead in single file, or 3 m or more behind the robot. They are carried on at the team's
pace: someone walking when last seen moves along the path as far as the leader's
farthest point has moved since, someone standing stays. A velocity that fades instead
(first try) left those hidden ahead behind the member in front of them, and the rules
then saw a pair too close to pass between, and someone beside a resting member. Tracks
keep a person's history through a gap, so that someone at the edge of the near zone does
not restart from zero speed. Memory 0 s against 30 s over S1 to S7 x 3 seeds:

| | 30 s | 0 s | 0 s better / worse |
|---|---|---|---|
| In range | 0.918 | 0.850 | 1 / 9 |
| Someone behind | 0.959 | 0.869 | 0 / 7 |
| Stuck (on terrain) | 0 | 3 | |
| Closest to anyone | 1.02 m | 0.90 m | 8 / 11 |
| Robot-caused closest | 1.91 m | 1.96 m | 12 / 9 |

30 s is kept. Only 0 and 30 s were run: 30 s is better than none, not shown best.

**Bugs fixed.**

- Detections were placed in the world with the robot's latest pose, not the one they
  were computed from: turning at 0.36 rad/s, the robot put someone standing 4.8 m away
  0.27 m off, fast enough to seem walking. The detector now stamps them with the time of
  its pose, and the follower node places them with the pose in TF at that time,
  waiting a step when TF does not have it yet.
- The path grew a breadcrumb at a time: the leader's s and the team's pace moved in
  steps, the pace off by up to 0.26 m/s. Projection now goes on past the far end along
  the last segment.
- Breadcrumbs 0.2 m apart turned the path 80 degrees where the leader started off,
  drifting sideways faster than walking forward; the robot stopped in the bend. They
  are now 1 m apart.
- Before the leader has walked, the path was the straight line to them, up to 1.2 m off
  the trail: the robot drove beside the people for 30 s. It now runs through everyone
  seen, in order (the team starts in single file, requirements section 6).
- Path kept behind the robot: 10 m, not 5 m, as team position looks 8 m back.

**The rule program**, for both (ADR 0011: they change together):

- Team position's pull grows with how fast someone behind gains, up to 0.15 m/s, instead
  of switching at 0.05 m/s; someone at the robot's pace switched it every step.
- Someone walking within 3 m behind is held back by the robot and does not gain: between
  10 and 15 m of the leader the robot now keeps the leader's pace rather than slowing to
  open the gap. Slowing, it kept them 0.2 m/s slower than the one they followed for 5 s,
  and they passed it (ADR 0012, note of 2026-12-12).
- Passing beside (note of 2026-12-12) is someone alongside, or still behind but 0.3 m/s
  faster than the robot's plan. Following the leader's line, up to 0.5 m off the trail's
  center, the robot had members drifting 1 m to its side: counted as passing, not as
  behind, they were let by. Alongside only, it kept ahead of real overtakers, blocking
  them 1.3 s longer per episode; the gain separates the two.
- For someone passing beside, the robot stands, also while yielding to someone else,
  rather than driving on at 0.3 m/s: on a bend it turned toward an overtaker, 0.32 m
  body to body (S7).

**Resting** is judged from the one a member would follow: standing for 3 s while the
nearest person ahead who is not resting (the leader, a member or the robot) walks away
from them. With the leader walking as the test, members waiting for a leader walking
back (S3) or queueing behind someone were judged resting, and the robot backed up to
pass them.

**Assumptions** the baseline and the rules now rest on: the team starts in single file
with the robot in it; overtakers walk clearly faster than the robot; members follow the
nearest person ahead who is not resting. The first is the task's start; the other two
hold for the script and, we expect, for most walking groups.

**Results**, S1 to S7 x 3 seeds, RPP, memory 30 s:

| | Teacher's rules, true inputs | Baseline |
|---|---|---|
| In range | 0.921 | 0.918 |
| Someone behind (excused) | 0.958 | 0.959 |
| Correct stops | 6 / 8 | 6 / 8 |
| Stuck | 0 | 0 |
| Blocking | 0.87 s | 2.66 s |
| RMS jerk | 0.45 | 0.76 |
| Steering reversals per minute | 0.12 | 3.4 |
| Closest to anyone | 1.17 m | 1.02 m |
| Robot-caused closest | 2.19 m | 1.91 m |

With true inputs the rules improved too: in range 0.893 to 0.921, robot-caused closest
1.98 to 2.19 m, blocking 0.94 to 0.87 s; RMS jerk 0.431 to 0.454.

**Limits of the baseline**, left as they are:

- It follows the leader's footsteps. The leader drifts within 0.5 m of the trail's
  center and reverses their turn 5.5 to 11 times a minute; the robot repeats about half,
  2.5 to 5 against 0 to 1 on the trail. It drives up to 0.7 m off the center, onto
  sidehill the trail avoids. Smoothing the path would cut its bends off ground the
  leader walked, and remove only part of a drift 3 to 9 m long.
- A member who stops after an overtaker cuts in ahead of them looks, for a few seconds,
  like one resting (S7, seed 100001, someone behind 0.40 in one run).
- It does not know the trail; the teacher does.

**Left for after phase 2.d.** The stand-in robot turns at 30 to 40 % of the commanded
rate (median, both methods), under a quarter half the time above 0.8 rad/s; on slopes of
14 to 25 degrees it stood still under commands for 30 s. The baseline, turning far more
often, suffers more: all three stuck episodes with memory 0 s, and one with 30 s before
the last fixes. To be checked in the robot model and its contact with the terrain
before phase 2.e.

## Implementation note (2026-12-13): the leader's path turning back

The stand-in now turns as commanded (ADR 0020), which closes "left for after phase 2.d"
above. With it, the baseline in S3 seed 100002 reversed for 85 s from 155 s, and in seed
100001 stuck. The breadcrumbs had folded back: the leader, about to walk back, stepped
1 m aside and turned around in three turns of about 60 degrees, one breadcrumb each.
Each was ahead of the last segment, so the path grew around and back, its far end
behind the leader; their s fell behind the robot's, and the rules backed away from a
leader walking back.

A breadcrumb now extends the path only within 45 degrees (`AHEAD`) of the chord over the
path's last 3 m (`CHORD`), or farther than REJOIN from it, as before. A leader drifting
sideways at 0.4 m/s while walking at 0.6 m/s is 34 degrees off. baseline_rpp, S1 to S7
with seeds 100000 to 100002, before and after: S3 in range 0.66 and 0.54 to 0.93 and
0.94 in those two episodes, none stuck; over all, in range 0.893 to 0.925, blocking 1.94
to 1.56 s, RMS jerk 0.652 to 0.562.

## Implementation note (2026-12-13): the teacher's terrain map (phase 2.e)

Option A for the perfect terrain map is built (`offroad_terrain`, "The teacher's map"):
`teacher_terrain_map_node` publishes the map from the DEM on `/teacher/terrain/grid_map`,
with slope and step from the same function as the map from point clouds
(`computeSlopeAndStep`), and the methods `teacher_rpp` and `teacher_mppi` run the rule
program on true inputs with the controller's costmap on that map. Shadow mode, the other
part of the teacher, comes in its own change.

The map is the DEM to 1 mm. Where the map from point clouds has seen the ground, the two
differ by 5 mm (median) and 2.3 cm (95th percentile) in elevation, 0.39 and 2.2 degrees
in slope. The safety filter still reads the map from point clouds, as for every method
(ADR 0014).

S1 to S7 with seeds 100000 to 100002, RPP, the same commit:

| | Teacher | Rules | Baseline, 30 s |
|---|---|---|---|
| In range | 0.921 | 0.921 | 0.920 |
| Correct stops | 0.75 | 0.75 | 0.67 |
| Robot-caused closest | 2.16 m | 2.19 m | 1.95 m |
| Robot-caused close time | 0.80 s | 0 | 0.67 s |
| Blocking | 0.87 s | 0.81 s | 2.25 s |
| Terrain interventions | 1 | 3 | 3 |
| Stuck | 0 | 0 | 1 |
| RMS jerk | 0.472 | 0.442 | 0.649 |
| Steering reversals per minute | 0.14 | 0.23 | 4.21 |

The teacher and the rules, which differ only in the terrain map, are in range alike in
every episode: on this trail, the map from point clouds is close enough for planning.
The gap to the baseline is the people and the path it does not know.

The teacher's close time is one episode, S7 seed 100002: 16.8 s. A member walked up
behind the robot from 1.40 to 0.99 m while the robot drove away. In one row the robot
turned 0.03 rad in place, and its corner swung toward the member at 0.053 m/s, above
`APPROACH_SPEED` (0.05 m/s); so the whole stretch counts as robot-caused. The rules, in
the same episode, came as close (1.03 m) without turning at that moment. This is the
metric's sensitivity left for phase 2.f, which must also consider turning.

## Implementation note (2026-12-13): the teacher in shadow mode

The decision for shadow mode (option A) is built. `teacher_shadow:=true` runs the
teacher beside any method: its rule program and RPP controller in the `teacher`
namespace, on true inputs and the terrain map from the DEM, its command on
`/teacher/cmd_vel`, which nothing sends to the robot. The recorder keeps it as
`teacher_cmd`. It is off by default, so that the measured methods do not pay for it.

The episode monitor waits for the teacher's first command as it waits for the method's
(`require_teacher_command`). Without it, beside `trail`, the teacher's first command came
2.5 s after the warm-up in one episode of seven.

Checked on S1 to S7 with seed 100000:

- Beside `trail`, as decided above: every row after the warm-up has a teacher command.
  They range from -0.5 m/s (backing from a leader walking back) to 1.0 m/s, turning up
  to 0.22 rad/s; the teacher asks for 1.0 m/s where `trail` drives 0.6, to catch up.
- Beside the teacher driving: the shadow command is the driving one, |difference| in
  speed 0 (median), 0.028 m/s (95th percentile) and 0.048 m/s (99th), in turn rate 0.004
  rad/s (99th). Shadow mode adds almost no error of its own with RPP.
- Real time: 6 % more per episode (24.7 s against 23.3 s).

Beside `trail` the teacher's speed went over the robot's 1.0 m/s in a few rows, to 1.04
m/s for 0.3 s at most; driving, it never did. Phase 3 decides whether labels are clipped
to the limits.
