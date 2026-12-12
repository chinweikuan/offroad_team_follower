# 0012. Team scripts: kinematic walkers along the trail

Status: Accepted
Date: 2026-12-06

## Context

The team is one leader and three members (requirements, section 2). They follow scripts
and do not react to the robot (section 8). Their true positions go to
`/team/ground_truth`, which the detector (ADR 0009), the observation's beacon (ADR 0010),
the teacher (ADR 0011) and the metrics read. Eight test scenarios, S1 to S8, each add a
situation to normal travel (section 6).

What the scripts must give:

- Control: a scenario must happen as designed. S7 needs two overtakes at nearly the same
  time.
- Variety: behavior cloning, DAgger and evaluation need many different episodes of the
  same scenario, not one replayed ten times.
- Reproducibility: the same seed gives the same team behavior.
- Reuse: the 2D simulator for residual RL (ADR 0008) must move the team the same way,
  or differences between the simulators would be mistaken for a gap between them.

The terrain is a 200 x 40 m strip along Weasel Trail (ADR 0004). `trail.csv` holds about
190 m of trail line, one point per meter. The trail is gentle (median grade 8 %), but it
crosses a steep sidehill (median 18 degrees), so there is little room to walk off it. At
0.6 m/s for 4 minutes the leader walks about 150 m.

Three questions are decided here: whether the people exist in Gazebo, how they move, and
how the scenarios' events are placed in an episode.

## Options

### Where people exist

**A. Data only.** The scripts publish positions; RViz and Foxglove show them as markers.
Gazebo has no people, so the terrain camera never sees them: the costmaps and the
observation's terrain channels never hold a person. On a real robot they do, since its
terrain map sees people. A student trained without them would meet person-shaped lethal
cells for the first time when deployed.

**B. Visual models without collision.** Cylinders of the detector's size (0.25 m radius,
1.7 m tall) in Gazebo, moved with `set_pose` every step. The terrain camera sees them,
as a real robot's sensors see people. The terrain map is built for this: a cell that
rises more than 0.5 m above the local ground goes to its obstacle layer, not the
elevation, and clears as soon as the ground there is seen free, or 3 s after it was last
seen (offroad_terrain, with a test of a person on the real terrain). Obstacles are lethal
in the costmap (ADR 0007). Four people at 10 Hz and over 20 times real time take about
900 calls a second between processes. Measured on 2026-12-06 with the terrain map, the
detector and the observation running, through the ROS bridge to Gazebo's `set_pose`
service: 25.2 times real time without the cylinders, 23.1 with them (one 60 s run
each), and every call succeeded with no lag.

**C. Models with collision.** The people do not react to the robot, so a collision
would pin the robot instead of moving them aside. Distances are measured by the metrics
anyway.

### How people move

**A. Kinematic scripts along the trail.** Each person has a distance along the trail s
and a lateral offset d. Rules set how s and d change: the leader walks at a speed, the
members keep a gap to the person ahead, an overtake moves d to the side and raises the
speed. Every number has a plain meaning, and each scenario happens as written. People
do not avoid each other unless a rule says so.

**B. Social force model** (Helbing and Molnar, 1995). Each person is a particle pushed
toward a goal velocity and away from others and from walls. Paths look natural and
people never overlap. But an overtake may not happen, or happen on the wrong side, and
the model is made for flat ground, so keeping people on a trail on a sidehill needs
extra forces and more tuning. Its realism is in how people react to each other; how they
react to the robot is what matters here, and the scripts leave that out in either case.

**C. Hand-written waypoints per scenario.** Simplest, but every episode of a scenario is
the same.

### What triggers an event

**A. Time only.** The time and the person are drawn from the seed. Every method meets
exactly the same team, but an event can miss the robot: the member "ahead of the robot"
in S6 may be behind it.

**B. The robot's state.** For example, an overtake starts once the robot is in the
middle of the team. The event always concerns the robot, but its time differs between
methods, and it never happens if the condition is never met.

**C. A time window, with the person picked from the robot's position.** The seed draws
the window. Within it, the script reads the robot's position to pick the person (S4: a
member behind the robot; S6: the nearest member ahead of it). After that the people
follow the script and ignore the robot.

## Decision

**People are visual models without collision (B), seen by the terrain camera.** The
robot then perceives people as a real one does: through the detector and as obstacles
in its terrain map, so the student trains on the inputs it would get when deployed. It
costs about 8 % of the simulation's speed.

**Kinematic scripts along the trail (A), with a weak repulsion between people** that
only keeps them from overlapping. Every scenario must happen as designed, and A makes
that a matter of writing it.

- Position: the trail point at s plus d along the trail's normal; height from the DEM.
- Leader: a base speed drawn per episode from 0.4 to 0.8 m/s, with small, smooth
  changes.
- Members: each keeps a gap to the person ahead, drawn per episode from 3 to 8 m, by
  speeding up or slowing down, up to 1.0 m/s.
- Lateral offset: drifts slowly within 0.5 m of the trail's center, "roughly in single
  file, but spread out locally" (section 2). An overtake moves it 1.0 to 1.5 m to one
  side and back once past.
- Team rule: when the last member is more than 30 m behind the leader, the leader stops
  and waits.
- The core is plain Python without ROS: given a seed and a time step, it returns
  everyone's position and state at each step. A ROS node publishes it. The 2D simulator
  uses the same core.

**Events are triggered by a time window, with the person picked from the robot's
position (C).** Reading the robot's position to cast the scene is the scenario's choice,
not a person reacting to the robot, so the assumption in section 8 holds. Methods may meet
different people in the same event, but that follows from where each method put the
robot, which is part of its performance.

| Scenario | Event | Drawn from the seed |
|---|---|---|
| S1 Normal travel | None | Speeds, gaps and offsets only |
| S2 Leader stops | The leader stops, then walks on | When; 20 to 60 s |
| S3 Leader backtracks | The leader walks back, then turns and walks on | When; 5 to 15 m |
| S4 One member overtakes | A member behind the robot speeds up and passes it | When; which side |
| S5 Last member rests | The last member stops; the team rule makes the leader wait | When; how long |
| S6 Member ahead of the robot rests | The nearest member ahead of the robot stops | When; how long |
| S7 Two members overtake at once | Two members behind the robot start overtaking within 3 s of each other | When; each one's side |
| S8 Unseen terrain | As S1, on another strip of terrain | As S1 |

The seed draws when the event's window opens, between 60 and 90 s into the episode; the
window closes at 120 s. The event starts at the first moment in the window when a member
fits (someone behind the robot in S4, for example). Events that need no member, such as
the leader's in S2 and S3, start when the window opens. If no member fits before the
window closes, the episode is marked "event not triggered". Such episodes are counted
and reported, never dropped.

Seeds are split: training uses seeds 0 to 9 999, testing 100 000 and up. S1 to S6 are
used in both, but testing meets them with seeds never trained on. The split is frozen
before any experiment (section 6).

## Consequences

- People in front of the robot appear twice: as detections, with an ID, and as lethal
  obstacle cells in the costmaps and the observation's terrain channels, without one, as
  ADR 0009 expects. Members beside or behind the robot are outside the terrain camera's
  view and known only to the detector.
- The baseline's Nav2 also plans around people it sees as obstacles. Moving obstacles
  can make its paths less steady; that is part of how the baseline performs.
- The safety filter can hit a person through the costmap as well as through the
  detector; ADR 0014 says how such a hit is counted.
- A team node spawns the cylinders at the start and moves them every 0.1 s of simulated
  time. Gazebo shows the team, which also serves the demo recording. RViz and Foxglove
  show the people in the camera's points, and as markers from `/team/ground_truth`.
- The teacher's perfect terrain map comes from the DEM and has no people; the teacher
  knows them from their true positions (ADR 0011).
- Overtakes are written as rules, so people pass each other only where a script says so.
  The repulsion only stops overlaps; it does not make people avoid each other
  naturally.
- The scripts know what each person is doing (walking, stopped, overtaking, resting) and
  where they are heading. They publish it for the metrics (ADR 0013) and as the
  members' intent for the teacher (ADR 0011).
- S8 needs another strip of terrain, cut as ADR 0004 allows. It affects only testing, so
  it is cut before evaluation, in phase 4.
- The numbers above (speeds, gaps, the event window, durations) are first choices. They
  are checked against how the episodes look and may change before the split is frozen.

## Implementation note (2026-12-06)

`offroad_team` settles three details the decision left open. The decision is unchanged.

- The start layout depends on the scenario where an event needs it. Every episode starts
  with at least one member behind the robot (ADR 0013); S7 starts with two, since
  otherwise it could trigger only if the robot fell back. With gaps of 3 to 8 m, the
  robot 10 to 20 m behind the leader and 1.75 m from its neighbors, the robot can never
  stand between the leader and the first member, so it starts with one member ahead and
  two behind, or two ahead and one behind; S7 keeps only the first. S6 also asks for a
  member ahead of the robot, which with these numbers every layout already has; the
  check stays in case the ranges change.
- An overtake ends 2 m past the person who was just ahead of the robot when it started,
  a member or the leader, and at the latest 1.5 m behind the leader. Ending it past the
  robot would make the overtaking member follow the robot. In the tests the member is
  ahead of the robot when the overtake ends.
- Members' IDs are shuffled along the file at the start, so that an ID says nothing
  about where its member walks.

## Implementation note (2026-12-07)

People now step around the robot. The cylinders have no collision and the scripts
ignored the robot, so members walking along the trail passed through it: in 5 of 9
episodes with the safety filter's test method (phase 1c). No real person walks through
a robot.

- Everyone passes the robot as they pass someone resting: 1.0 m to its side, until 1 m
  past it. They start once they would reach it within 4 s at their speed relative to
  it, so that a member a little faster than a robot keeping its place in the team does
  not step aside. A robot more than 2.5 m from the trail's center is not in the way.
  Nobody steps sideways into the robot alongside.
- Only the offset changes. Nobody slows down or waits for the robot, so the team's
  progress along the trail stays the same for every method, as the assumption in
  section 8 intended; section 8 now names this one reaction. The cost: a member
  follows its gap behind the person ahead even when the robot is just in front of it,
  and comes within 0.24 m of a robot that brakes there.
- Stepping aside to pass now moves at 0.8 m/s instead of the drift's 0.4 m/s. At 0.4,
  a member starting an overtake 1.7 m behind the robot, or setting off 1.9 m behind it
  at the start, reached it before being clear of it.
- With several people, or the robot, in the way, the pass clears them all on the
  shorter side. Before, the first one in the list set the offset, and an overtaking
  member who passed a person 3.5 m ahead at 0.58 m walked into the robot 0.8 m ahead.
  With one in the way the side is chosen as before.

Over 30 testing seeds per scenario, a robot standing at its start was passed at least
0.49 m away, body to body; the events, the people's distances to each other and the
team's span are unchanged. The decision is unchanged.

## Implementation note (2026-12-09)

People also pass the robot once they are gaining on it at all within 0.5 m, body to body
(`ROBOT_PASS_GAP`). With the 4 s rule alone, a member 0.04 m/s faster than the robot
ahead started only about 0.16 m behind it: with the `trail` method over S1, seeds 100000
to 100019, members came within 0.02 to 0.36 m of it in 6 episodes, and in a second run
of the same seeds within -0.41 m (overlapping) in one. With the new rule the closest any
member came of their own motion was 0.46 m. The decision is unchanged.

One episode of that run showed an overlap of 0.35 m that did not happen: during a 5.4 s
gap between recorded rows, the robot's position was new and a member's was not.

## Implementation note (2026-12-09)

People pass the robot 1.1 m to its side between centers (`ROBOT_PASS_OFFSET`), 0.59 m
body to body; they still pass each other 1.0 m apart. At 1.0 m, 0.49 m body to body,
people passed the robot closer than the 0.5 m it has to keep (requirements, 5.2), and a
robot driving on beside someone overtaking it brought its front corner 2 to 3 cm closer:
in 9 of 35 `trail` episodes over S1 to S7 the robot-caused minimum was 0.47 to 0.49 m
(ADR 0017). With 1.1 m, over the same episodes it was at least 0.57 m; ends, people
interventions (median 3) and blocking events (37 against 39) stayed about the same. The
decision is unchanged.

## Implementation note (2026-12-12)

**Members keep their distance from the robot.** A member kept their gap to the nearest
person ahead and only stepped around the robot when they would reach it soon. With the
robot inside a member's gap, the member walked 0.5 to 1 m behind it, body to body, for
minutes; nobody walks so close behind a loaded robot, and every such stretch counted as
the robot blocking them (up to 45 s an episode with the rule program, ADR 0018). Members
now also stay `ROBOT_KEEP` behind the robot when it is nearer ahead than the person they
follow: 1.5 m body to body, rule 4.2's safety distance. Two exceptions keep the team
moving:

- A member overtaking by the scenario (S4, S7) ignores the robot, as before.
- A robot slower than the person the member follows by more than `ROBOT_SLOWER` (0.2 m/s)
  for `ROBOT_PATIENCE` (5 s) is passed, as before. Passing it at once, members passed a
  robot starting off or slowing a moment for the safety distance, leaving nobody behind
  it for the rest of the episode; a robot standing still is still passed.

With the rule program on S1 to S7, blocking fell from 6.5 to 1.2 s per episode (17
episodes better, 1 worse) with the other metrics within run-to-run variation (ADR 0018,
note of 2026-12-12). With `trail`, which does not avoid people, the ends, range and
stuck episodes were as on 2026-12-09; people interventions rose from 10 to 12 per
episode, as members now follow 1.5 m behind it.
