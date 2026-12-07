# 0014. Safety filter: terrain and nearby people, interventions counted by cause

Status: Accepted
Date: 2026-12-06

## Context

Every method's velocity command passes through one shared filter that slows or stops
the robot instead of letting it drive into a lethal cell (ADR 0008). How far it looks
ahead and how it slows were left to phase 1, and so was whether it should also read the
near zone of the people detector (ADR 0009).

People are cylinders in Gazebo that the terrain camera sees (ADR 0012). A person in
front of the robot becomes lethal obstacle cells in the costmap, so a filter reading
only the costmap already stops for them. But the terrain camera looks only ahead, and
obstacles are forgotten 3 s after they were last seen: people beside or behind the
robot are not in the costmap. The detector sees everyone within 3 m all around the
robot, perfectly (ADR 0009).

The safety metrics (requirements, section 5.2) count only approaches the robot causes,
moving toward a person faster than 0.05 m/s:

1. minimum distance to anyone, absolute, at least 0.5 m;
2. total time closer than 1.5 m per run, absolute, at most 5 s (provisional);
3. filter interventions per run, relative.

## Options

### A. The costmap only

The filter protects people only where the costmap holds them, in front of the robot;
beside and behind it, people are the method's own responsibility. There, every people
metric comes from the method's decisions alone: when a method backs or turns into a
member and comes within 0.2 m, the minimum distance says so and fails it. But a policy
that is still learning, or meets something it was not trained on, may drive into a
person beside it, which no real robot's design allows.

### B. The costmap and people in the near zone

The filter also stops the robot when the command would take it within 0.5 m of a person
in the near zone while it moves toward them. Mobile robots that work near people have
such protective fields, usually from a safety lidar (ISO 3691-4 requires them for
driverless industrial trucks). But detection within 3 m is perfect, so the filter
almost guarantees metric 1 for every method, and that row no longer separates the
methods. After an intervention, the rest of the episode also mixes the method's
decisions with the filter's, which reaches metric 2 indirectly: a method held at 0.5 m
may stay within 1.5 m longer than it would have.

### C. As B, with interventions counted by cause

Terrain interventions and people interventions are counted and reported separately.
A method that is safe only because the filter stops it shows a high count of people
interventions.

## Decision

**C.** The filter is the last line of defense, as on a real robot. The behavior the
project studies (keeping 1.5 m, not blocking, not passing between members) happens
well outside 0.5 m, and leaning on the filter becomes visible in its own metric instead
of hiding.

How the filter works:

- It sits between the method and the robot: the method publishes on `/cmd_vel_raw`, the
  filter publishes on `/cmd_vel`. Every method, including the baseline and the teacher,
  goes through it.
- Prediction: the command is held for 1 s along its arc. The robot's footprint
  (0.7 x 0.52 m, as in the costmaps) is checked along the arc every 0.1 s.
- Costmap: the filter reads the terrain-only costmap of the observation (ADR 0010), not
  the baseline's Nav2 costmaps, so tuning the baseline does not change the filter. A
  lethal cell under the predicted footprint is a hit. Cells already under the footprint
  when the command arrives are ignored, so the robot can always move out, for example
  when a member walks up to it and the costmap marks the cells it stands on.
- People: near-zone detections. A hit is a predicted point within 0.5 m of a person,
  measured as the metrics measure it, while the robot closes on them faster than
  0.05 m/s. A person walking up to a stopped robot is not a hit, as in the metrics.
- Response: the linear velocity is lowered to the highest value whose prediction has no
  hit, down to zero. The angular velocity is kept, so the robot can still turn away. If
  turning in place would itself hit, the robot stops.
- Every step records the command before and after filtering and the cause: none,
  terrain or people. A costmap hit within 1 m of a detected person, in either zone,
  counts as people: people in front show up in the costmap as obstacles, and counting
  those hits as terrain would mix the two causes.
- An intervention is a continuous stretch of changed commands, counted once with its
  cause, so a 3 s stop counts once, not 30 times. Its duration is recorded too.

## Consequences

- Requirements, section 5.2, change:
  - Metric 1 keeps its absolute threshold, noted as guaranteed by the filter for
    approaches the robot causes. It now checks that the filter works.
  - Metric 3 splits into terrain interventions and people interventions, both relative,
    with thresholds set after the first measurements.
  - Metric 2 is also reported on the episodes without people interventions, to check
    that the conclusions hold there too.
- People interventions start as a relative metric. Ideally there are none, but a student
  may cause a few in situations it was not trained on; whether to make it absolute is
  reviewed after the first measurements.
- Behavior cloning learns from the teacher, which keeps 1.5 m from everyone, not from the
  filter. DAgger labels come from the teacher's shadow command, computed before the
  filter, so the student never learns the filter's stops as its own behavior.
- The filter reads near-zone detections, so it shares the detector's assumptions:
  perfect detection within 3 m all around. With the noise hooks of ADR 0009 turned on,
  the filter sees the same noise.
- Unseen ground is free in a costmap (ADR 0007), so the filter does not stop the robot
  from driving into ground it has not seen. Keeping to seen ground is left to the
  methods, through the observation's seen fraction (ADR 0010).
- The 1 s horizon, the 0.5 m radius and holding the angular velocity are first choices,
  tuned with the baseline in phase 2. The 1 s horizon at the robot's top speed of
  1.0 m/s reaches 1 m ahead, well inside the 3 m near zone.

## Implementation note (2026-12-07)

`offroad_safety` implements the filter. Details the decision left open:

- **Distance to people** is measured body to body: from the edge of the robot's
  footprint to the surface of the person's cylinder, negative when they overlap. Center
  to center, 0.5 m would already be a collision (half the robot's length, 0.35 m, plus a
  person's radius, 0.25 m). Requirements, section 5.2, note 1, now says so, and the
  metrics will use the same function.
- **Closing speed** is how fast that distance shrinks between two predicted footprints,
  with the person held where they are, so only the robot's own motion counts.
- **Lowering the speed**: the command's linear velocity, then multiples of 0.1 m/s below
  it, then zero. Steps of 0.05 m/s would let the robot creep toward a person at exactly
  the closing threshold.
- **Earliest hit**: the cause is that of the first predicted footprint that hits; at the
  same footprint, a person wins.
- **Pose**: the robot's true pose from `/odom`, as the observation uses (ADR 0006).
- **When it runs**: each command is filtered when it arrives. Every 0.1 s of simulated
  time a watchdog sends zero if no command has come for 0.5 s: Gazebo's drive keeps the
  last command it received, so a method that stops publishing would leave the robot
  driving. Zero is also sent while the pose, the costmap or the detections have not
  arrived. These two are recorded as their own causes, not as interventions.
- **The episode** waits for the filter node too, and the `forward` method (straight
  ahead at 0.5 m/s, from the end of the warm-up) checks the filter in episodes. It is a
  test method, not one of the compared methods.

The decision is unchanged.
