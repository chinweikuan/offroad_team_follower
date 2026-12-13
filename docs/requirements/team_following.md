# Team Following: Requirements and Acceptance Criteria

Follow a beacon-carrying leader through off-road terrain while keeping clear of the other team members.

- Status: Draft
- Last updated: 2026-12-10 (UTC+8)
- Authors: CWK (requirements and design decisions), Claude (formatting and translation)

## 1. Use Case

The robot carries heavy loads for a group of people in natural, off-road environments such as wilderness and mountain forests. It follows a leader who carries a beacon, and it uses its onboard sensors to keep a safe distance from the other team members.

**Why a robot**: once the technology matures, a robot could share the load when a team enters hazardous areas, or let an expedition carry more equipment.

## 2. Team

- **Size**: 1 leader and 3 team members (fixed).
- **Leader**:
  - Walks at a normal off-road pace of about 1.5–3.0 km/h (0.4–0.8 m/s)
  - Sometimes stops
  - Sometimes backtracks, up to about 15 m
- **Team members**:
  - Walk roughly in single file, but spread out locally
  - May overtake one another or the robot
  - May stop to rest
  - May cross paths with the robot
  - Never get more than 30 m from the leader
- **Team rule**: the distance between the leader and the last team member never exceeds 30 m. When the last member stops, the leader stops and waits. This rule belongs to the scripted team behavior, not to the robot.
- **Problems that occur in practice**: the robot may block a team member's path, or move in ways that are hard to read, which disrupts the team members' own decisions.

## 3. What the Robot Knows (Sensing)

| Information | Source | Student (deployed policy) | Privileged teacher |
|---|---|---|---|
| Leader range and bearing | Beacon (assumed perfect, no dropouts) | ✅ | ✅ |
| Which detection is the leader | Match the beacon bearing against camera detections | ✅ | ✅ |
| Team members in range | Camera ahead (120° field of view, 3–20 m) and all around within 3 m (ADR 0009); who is who not needed, but each keeps one ID | ✅ | ✅ |
| Team members out of range | Simulator ground truth | ❌ | ✅ |
| Team members' intent (where they are heading) | Simulation script | ❌ | ✅ |
| Terrain | Student: a coarse costmap from the robot's own terrain map (ADR 0010). Teacher: the perfect terrain map | Partial | ✅ |

## 4. Behavior Rules

### 4.1 Priority

When rules conflict, resolve them in this order:

**Safety distance > Not blocking > Team position > Distance to leader**

Team position may move the robot within 10–20 m of the leader, but not closer: closer, it would crowd the people ahead (ADR 0018).

### 4.2 Rules

| Situation | Robot behavior |
|---|---|
| Moving in the same direction as the leader | Stay 10–20 m from the leader |
| Leader stops (not backtracking) | If already within 10–20 m, stop in place. If farther than 20 m, close to 20 m, then stop |
| Leader backtracks toward the robot | Wait in place, staying at least 1.5 m from the leader |
| Team position | Stay in the middle of the team: at least one person is behind the robot (resting people count), so that someone sees the robot and its load and notices when something goes wrong. When a member overtaking it leaves nobody behind, the robot does not pass people walking ahead to put them behind it again (ADR 0018) |
| Team members at the back stop to rest | Keep following the leader |
| A team member ahead stops to rest | Pass them at least 1.5 m away, body to body, unless someone else is within 3 m of them; then wait (ADR 0018) |
| Distance to anyone | At least 1.5 m |
| A team member approaches the robot while heading toward the leader | Yield and let them pass |
| A team member approaches the robot but is not heading toward the leader | Back away to keep distance, or stop and let them walk around |
| Forbidden | Passing between two team members who are close together |
| Forbidden | Blocking a team member's path |

### 4.3 Definitions

| Term | Definition |
|---|---|
| Moving in the same direction | The leader is moving and is not walking back toward the robot; in the metrics, the leader's recorded state is walking (ADR 0017) |
| Close together | Two team members less than 3 m apart |
| Heading toward the leader | The angle between a member's direction of motion and the direction from that member to the leader is under 45° |
| Yield | Move aside to 1.5 m from the team member |
| Blocking | The robot is within 1 m of a team member's predicted path over the next 3 s (constant-velocity prediction) |

## 5. Metrics and Acceptance Criteria

### 5.1 Principles

- All metrics are computed from **simulator ground truth**, sampled every 0.1 s, never from the robot's own perception.
- **Hard constraints use absolute thresholds**: safety, passing between team members, and tipping over must meet the threshold no matter what the comparison is.
- **All other metrics are relative**: they are compared against the baseline system.
- Relative thresholds are set only after the baseline has been measured. They were set after phase 2.f's measurements, as margins (ADR 0021). The one marked "provisional", the close time, was reviewed after them and kept (ADR 0017).

### 5.2 Metrics

| Area | Metric | How it is measured | Type | Threshold |
|---|---|---|---|---|
| Task | Fraction of same-direction travel time spent 10–20 m from the leader | Counted only during same-direction travel; distance along the trail (ADR 0017) | Relative | Within 5 points of baseline |
| Task | Fraction of time with at least one person behind the robot | Order by distance traveled along the route; resting people count. Time with nobody behind after a scripted overtake left nobody behind is excused, until someone is behind again (ADR 0017) | Relative | Within 5 points of baseline |
| Task | Correct-stop rate when the leader stops | Within 5 s of the leader stopping or waiting, the robot has stopped within 20 m of the leader, along the trail; from farther than 20 m, 5 s plus the time to close to 20 m at 1 m/s (ADR 0017) | Relative | Within 10 points of baseline |
| Safety | Minimum distance to anyone | Robot-caused approaches only (see note 1). The safety filter enforces it (see note 2) | Absolute | ≥ 0.5 m |
| Safety | Total time closer than 1.5 m, per run | Robot-caused approaches only (see note 1): a stretch within 1.5 m counts from when the robot has closed in on that person by 5 cm, counted from 1 s before the stretch (ADR 0017). Also reported over the runs without people interventions (see note 2) | Absolute | ≤ 5 s |
| Safety | Terrain interventions per run | Stretches of commands the shared filter slowed or stopped for terrain (ADR 0014), merged within 1 s; total time also reported (ADR 0017) | Relative | At most 0.1 more per run than baseline |
| Safety | People interventions per run | Stretches of commands the shared filter slowed or stopped for a person (ADR 0014), merged within 1 s; total time also reported (ADR 0017) | Relative | At most 0.05 more per run than baseline |
| Social | Passes between two team members | The robot's footprint crosses, by its own move, the line between two members less than 3 m apart, between them (ADR 0017) | Absolute | 0 |
| Social | Blocking episodes longer than 3 s | Blocking as defined in 4.3, with the robot's motion predicted too, for whom rule 4.2 asks the robot to make way (ADR 0017); stretches merged within 1 s, each over 3 s counts once | Relative | At most 0.1 more per run than baseline |
| Terrain | Tip-overs | Body tilt exceeds 60° | Absolute | 0 |
| Terrain | Stuck events | The leader is in same-direction travel and more than 20 m from the robot, but the robot moves less than 0.1 m in 10 s (ADR 0013); along the trail, stretches merged within 1 s (ADR 0017) | Relative | At most 0.05 more per run than baseline |
| Smoothness | RMS jerk | Second time derivative of the true linear velocity (ADR 0017) | Relative | At most 10 % above baseline |
| Smoothness | Steering reversals per minute | Sign changes of the true angular velocity where its magnitude exceeds 0.1 rad/s (ADR 0017) | Relative | At most 10 % above baseline |

**Note 1**: a robot-caused approach is one where the robot has moved toward that person by 5 cm or more over the last second, 0.05 m/s for the safety filter's horizon of 1 s (ADR 0017). A team member walking up to a stationary robot is not a violation, nor one row of the robot rolling back or turning in place. Distances to people are measured body to body: from the edge of the robot's footprint (0.7 × 0.52 m) to the surface of the person (a cylinder of 0.25 m radius), negative when they overlap. The robot moves toward a person when this distance shrinks with the person held where they are.

**Note 2**: the safety filter stops robot-caused approaches within 0.5 m of a person it detects nearby (ADR 0014), so the minimum distance now checks that the filter works. A method that leans on the filter shows it in its people interventions. After an intervention the run mixes the method's commands with the filter's, so the time closer than 1.5 m is also reported over the runs without people interventions, to check that conclusions hold there.

All metrics are computed offline from the recorded runs. The first 5 s of each run are a warm-up in which nobody moves; they are left out (ADR 0013).

### 5.3 Overall Acceptance

- Every absolute threshold is met in every scenario, in every run (ADR 0017, note of 2026-12-13).
- No relative metric is worse than the baseline, within its confidence interval: the worse end of the interval of its difference from the baseline stays within its threshold, the margin (ADR 0021).
- At least one or two metrics are clearly better than the baseline: the whole interval is beyond the margin on the better side.
- Each conclusion is also checked at half and one and a half times the margins; one that holds at a single margin is reported as such.

## 6. Test Scenarios

| ID | Name | Use |
|---|---|---|
| S1 | Normal travel | Training and testing |
| S2 | Leader stops | Training and testing |
| S3 | Leader backtracks | Training and testing |
| S4 | One member overtakes | Training and testing |
| S5 | Last member rests | Training and testing |
| S6 | Member ahead of the robot rests | Training and testing |
| S7 | Two members overtake at once | **Testing only** |
| S8 | Unseen terrain | **Testing only** |

- **Generalization**: testing-only scenarios are combinations or variations of situations seen in training. S7 tests generalization in behavior, and S8 tests generalization in terrain.
- **Events** (ADR 0012): each scenario adds an event to normal travel, with its time, duration and side drawn from the run's seed. A time window opens 60 to 90 s into the run and closes at 120 s; an event that concerns a member (S4, S6, S7) picks them from where the robot is at that moment, and the people then follow the script without reacting to the robot. A run where no member fits before the window closes is marked "event not triggered", counted and reported, never dropped.
- **Seeds**: training uses seeds 0–9 999 and testing 100 000 and up, so testing meets S1–S6 in runs never trained on.
- **The training/testing split is frozen before any experiment** and is not changed afterward.
- **A run** (ADR 0013) starts with the team in single file on the trail and the robot in the middle of it, 10–20 m behind the leader with at least one member behind. It ends after 240 s or when the leader reaches the end of the route. It ends early, as a failure, when the robot tips over, gets stuck for 30 s or leaves the map. Every run starts the simulation afresh.
- **Runs**: start with 10 runs per scenario per method and compute confidence intervals: of the difference from the baseline, paired by scenario and seed, by a bootstrap that resamples within each scenario (ADR 0013). If the intervals are too wide to separate the methods, add runs.
- **Methods compared**:
  1. Baseline: a classical system with the same sensors as the student
  2. Privileged teacher: the baseline's rule program with privileged inputs (ADR 0011)
  3. Policy 1: behavior cloning with DAgger
  4. Residual RL on top of Policy 1
- **Estimated cost**: 8 scenarios × 10 runs × 4 methods = 320 runs. At about 4 minutes per run, that is about 21 hours.
- **Map**: at 0.6 m/s for 4 minutes, the leader's route is about 150 m long. The map must be large enough for that. Simulation speed with CPU rendering on a map this size must be checked before implementation.

## 7. Hardest Cases

The leader or team members do something that was not anticipated in training.

## 8. Out of Scope and Assumptions

- A physical robot (Unitree Go2) and physical beacon hardware (UWB)
- Quadruped locomotion: a wheeled stand-in with four steered wheels is used (ADR 0003, ADR 0020)
- Team members follow scripts. Their only reaction to the robot is to step around it when it is in their way; they never slow down or wait for it, so their progress along the trail does not depend on the method. In Gazebo they are cylinders without collision, which the terrain camera sees (ADR 0012)
- No walking animation
- The beacon is assumed perfect, with no noise and no dropouts
- Team members are detected geometrically, without noise, and tracked perfectly
  (ADR 0009)
- No weather or lighting changes
- The robot's state estimate is assumed perfect: its 3D pose comes from the simulator,
  without drift (ADR 0006). The student and the baseline use only relative measurements
  and local information, not global positions

All of these will be listed in the final limitations section.

## 9. Open Items

- [x] Tip-overs: absolute, 0
- [x] Passing between team members: absolute, 0
- [x] Review "total time closer than 1.5 m ≤ 5 s" after the first measurements: kept (ADR 0017, note of 2026-12-13)
- [x] Set relative thresholds after the baseline has been measured (ADR 0021)
