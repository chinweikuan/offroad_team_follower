# 0016. Go2's slope capability: a low center of mass, 35 degrees and terrain memory

Status: Accepted
Date: 2026-12-09

## Context

ADR 0015 made slopes lethal from 30 degrees, at the stand-in's tipping limit, and found
that the robot stopped at the trail's steep places for about 10 s and then drove on.
That was checked before the main evaluation:

1. **Forgetting let the robot over lethal ground.** The terrain map forgot a cell not
   seen for 10 s (`max_cell_age_sec`). At 118.5 m, with the robot stopped, a cell beside
   a lethal one was not seen again: points within 0.45 m are dropped as the robot's own
   body. Once it was forgotten, the lethal cell's slope was computed from fewer
   neighbors, 22.6 degrees instead of 33.5, and the filter let the robot go; the
   elevation model has about 31 degrees there. Forgetting, not the ground, ended the
   stops.
2. **Without forgetting the stand-in stays stuck.** Keeping every cell while it is in
   the map, 6 of 20 `trail` episodes (S1, seeds 100000 to 100019) stopped for good, 4 at
   118.4 to 118.7 m and 2 at 22 to 23.5 m, in front of ground steeper than 30 degrees.

A trail tread cut into the slope (ADR 0015, option B) would remove the steep ground, but
the project is about off-road following: a robot that only manages a cut trail would be
stuck where there is none. The robot the stand-in represents, Go2, is rated for 40
degree slopes (Pro and EDU; about 16 cm steps). So the question became whether the
stand-in can be made to drive what Go2 can.

The stand-in on plane slopes, 10 s still and 10 s driving at 0.5 m/s, before this change:

| Slope | Facing uphill | Facing downhill | Across |
|---|---|---|---|
| 25 degrees | holds; **tips over backwards driving up** | holds, drives | holds, drives |
| 30 degrees | **tips over backwards standing** | holds, drives | creeps 5 cm, drives |
| 35 degrees | tips over | slides away | slides away |
| 40 degrees | tips over | slides away | slides away |

Across the slope it held at 31 degrees and slid away from 33. The wheels' friction
coefficient of 1.5 should hold to 56 degrees; why it slid earlier was open since
ADR 0003. Each candidate cause was tested on its own, across a 33 degree plane:

| Change | Result |
|---|---|
| A 0.5 x 0.5 x 0.2 m box of the same mass, friction 1.5 | holds even at 40 degrees |
| Wheel friction 1.5, 5 or 100 | slides the same; at 0.5 it slides from 30 degrees |
| Friction 1.5 on the ground as well | no better |
| Spheres instead of cylinders as wheels | slides |
| Wheels fixed to the body, no drive plugin | slides |
| One rigid body on four spheres, center of mass 0.38 m high | slides |
| The same, center of mass 0.30, 0.25 or 0.10 m high | holds; at 0.25 m and lower, even 40 degrees |

Neither friction nor the wheels nor the drive limits it: the height of the center of
mass does. Friction on the downhill wheels turns the body toward its downhill side.
Where half the track over the height of the center of mass, 0.22 / 0.38 = 0.58, falls
below the slope's tangent, holding fully would tip the body over, and the simulator
lets it slide instead. Tipping backwards facing uphill at 30 degrees has the same cause
along the wheelbase. Moving only the stand-in's center of mass down to 0.23 m, a ratio
of 0.96, it held 40 degrees facing up, down and across; at 0.30 m it held 33 and slid
at 40.

## Options

### A. Lower the center of mass

Move part of the body's mass into a hidden ballast low between the wheels, keeping the
total mass, the body, the wheels and the sensors where they are. A real Go2 on a steep
slope lowers its body and widens its stance; the stand-in cannot, and the low mass
stands in for that. One parameter, and it holds 40 degrees in every direction.

### B. Widen the wheels as well

The safety filter's footprint is 0.52 m wide, so the wheels can move out to a half track
of about 0.24 m, 0.02 m more. The center of mass still has to come down to about
0.25 m, so this changes more for little gain.

## Decision

**A: 42 % of the body's mass stays where it is and the rest, 10.4 kg, is a ballast at
axle height**, which puts the center of mass 0.22 m above the ground, half the track
and wheelbase over its height 0.96. **Slopes are lethal from 35 degrees**, 5 below what
the stand-in holds. **The terrain map keeps a cell until it leaves the map**, 6 m from
the robot (`max_cell_age_sec: 1.0e6`).

The stand-in on plane slopes after the change: at 25, 30, 35 and 40 degrees, facing up,
down and across, it held still and drove at 0.5 m/s, 24 of 24 cases, without tipping or
sliding.

With the `trail` method over S1, seeds 100000 to 100019:

| | ADR 0015's decision | No forgetting, stand-in before | **Decision** |
|---|---|---|---|
| Center of mass | 0.38 m | 0.38 m | **0.22 m** |
| Lethal slope | 30 degrees | 30 degrees | **35 degrees** |
| Cells forgotten after | 10 s | never | **never** |
| Stopped for good | 0 | 6 | **0** |
| Tipped over | 0 | 0 | **0** |
| Past 65 m / 119 m | 20 / – | – | **20 / 19** |
| Terrain stops of 5 s or more | 15, in 11 episodes | – | **0** |
| Terrain interventions | 0 to 12 per episode | – | **1 in all** |
| Largest tilt | 29.7 degrees | – | 29.7 degrees |
| Farthest from the center line | 0.18 m | – | 0.18 m |

15 episodes ended at the time limit and 5 at the route's end. The one that did not pass
119 m started at 13 m and drove at a steady pace, without stopping, to 111 m.

## Consequences

- The stand-in drives what Go2 is rated for, so the trail's steep stretches test the
  methods, not the stand-in. Its dynamics differ from Go2's more than before: the body
  is lighter and the ballast low, so it rocks and turns differently. Turning skid
  (ADR 0003) is unchanged.
- `go2_constants.xacro` holds the body's mass and a factor on all of it (1.0 for the
  hardware model); `go2_sim.urdf.xacro` sets 0.42 and `sim_drive.xacro` adds the
  ballast. `test_urdf.py` checks that the total mass is unchanged and that the ratio is
  at least 0.95. `test_slope.launch.py` now holds 40 degrees facing up, down and across;
  the stand-in before this change fails it in all three.
- Steps stay lethal from 0.15 m. On 0.15 m cells a smooth 35 degree slope differs by
  0.149 m between diagonal neighbors, just under it, so steps could stop the robot
  below 35 degrees; in the 20 episodes it did not happen. Go2's 16 cm is the next step
  if it does.
- Unseen ground is still free (ADR 0007), but ground once seen lethal stays lethal while
  it is in the map, so the filter no longer lets the robot over it after waiting.
- A low object that moves away, such as a crouching person or a dog, stays in the
  terrain until its cells are seen again or leave the map. People taller than 0.5 m are
  in the obstacle layer, which still forgets after 3 s. The simulation has no such
  objects.
- With a real robot's drifting position, old cells would sit in the wrong place. The
  simulation uses the true pose (ADR 0006); a real deployment would need an age limit or
  localization again.
- ADR 0007 is now superseded in its slope threshold by this record and in its step
  threshold by ADR 0015; ADR 0015's slope threshold is superseded by this record.

## Note (2026-12-13)

"Turning skid (ADR 0003) is unchanged" no longer holds: the wheels steer (ADR 0020), and
the robot turns as commanded on slopes up to 30 degrees, where skid steering locked it
facing up or down the slope. The stand-in still holds 40 degrees facing up, down and
across (`test_slope.launch.py`), with the steering links' 0.4 kg counted in its mass.
The decision is unchanged.
