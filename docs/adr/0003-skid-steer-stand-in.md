# 0003. Four-wheel skid steering for the simulation stand-in

Status: Steering superseded by 0020
Date: 2026-12-04

## Context

Quadruped locomotion is out of scope (docs/requirements/team_following.md, section 8), so
in simulation a wheeled stand-in moves the Go2-sized body. The stand-in ported from
ros2_offroad_follower had two drive wheels at the sides (y = +/-0.22 m) and two
frictionless balls front and rear (x = +/-0.22 m), all touching the ground. In the code
the balls were the links `caster_front` and `caster_rear`; they did not roll like casters
but slid, so this record calls them balls.

On the generated terrain the robot slid 3.4 m downhill from the spawn point (18.6 degree
slope) with no command, while odometry reported zero. Experiments on plane slopes:

- Across a 10 or 25 degree slope the robot slid away and kept speeding up; at 15, 18.6
  and 20 degrees it held. Nose downhill it never slid. The results repeated exactly.
- Contact sensors: while sliding, usually only one drive wheel touched the ground; both
  balls did. When the robot held, both drive wheels touched.
- The drive wheels did not turn (joint velocity 0, checked against a driving run), so
  the locked wheels skidded.
- The deceleration, compared with sliding without friction, implies the drive wheels
  carried about 3 % (10 degrees) to 10 % (25 degrees) of the weight.

The balls sat on the line through the center of mass, so they carried most of the weight
and the drive wheels mainly kept the body from rolling over. Friction is the friction
coefficient times the normal force, so the wheels' coefficient of 1.5 gave almost no
grip, and the balls' coefficient of 0 gave none.

Giving the balls friction would not help: they do not roll, so with most of the weight
on them they would drag harder than the lightly loaded wheels could push, and the robot
could not drive.

## Options

### A. Raise the balls a few millimeters

The wheels carry the weight and the balls touch only when the body pitches. Smallest
change. Real robots are not built this way, the body rocks front to back between the
balls, and on uneven ground the balls would still touch often.

### B. Four driven wheels at the corners (skid steering)

No balls. The weight rests on four wheels that all have friction. Turning makes the
wheels skid sideways, as on many field robots with skid steering.

### C. Move the balls off the center of mass, e.g. a triangle

Keeps two-wheel drive, but changes the layout of the robot, and the weight split on
slopes could still go wrong.

## Decision

Use B. For a fix to the sliding bug, the main principles are a small change that solves
the problem and a design close to what a real robot might use. A is not how a real robot
would be built and lets the body rock front to back. C changes the design direction of
the robot entirely and could still fail. B keeps the change small, puts the weight on
wheels that grip, and four corner contacts are closer to a quadruped's stance.

## Consequences

- `test/test_slope.launch.py` places the robot across a 25 degree slope and requires it
  to move less than 5 cm in 10 s. It fails on the old stand-in (slid 333 m) and passes on
  the new one. At 20 degrees the old stand-in happened to hold, so that angle would not
  catch the bug.
- On plane slopes the new stand-in holds up to 25 degrees in both orientations, slides
  slowly across 30 degrees (0.13 m in 10 s) and slides at 35 degrees, without tipping
  over. A coefficient of 1.5 should hold to 56 degrees; why it slides earlier is not
  known yet. Go2 is rated for 40 degrees, and about 1 % of the real terrain around Weasel
  Trail is steeper than 37 degrees.
- Turning in place skids the wheels, so odometry overestimates rotation: 180 degrees
  against 116 degrees true for 3 s at 1 rad/s. Not fixed yet. Options: set DiffDrive's
  wheel separation to an effective track (about 0.68 m), or correct heading with the IMU
  when localization is added.
- Straight-line odometry is accurate (2.09 m against 2.10 m true). The old stand-in read
  about 4 % short.

## Implementation note (2026-12-08)

The drive's linear acceleration is now limited to 1 m/s² (ADR 0015). Without a limit the
drive jumped from 0 to 0.6 m/s at once when the safety filter let the robot go, and on a
16 degree climb the stand-in tipped over backwards in 5 to 7 of 10 episodes. The
decision is unchanged.

## Implementation note (2026-12-09)

The sliding above 30 degrees is explained (ADR 0016): not friction but the center of
mass, 0.38 m high over a half track and wheelbase of 0.22 m. Where that ratio falls below
the slope's tangent the stand-in tips over or, holding fully being impossible without
tipping, slides. Most of the body's mass is now a hidden ballast at axle height, which
puts the center of mass at 0.22 m; the stand-in holds and drives 40 degree slopes in
every direction. The decision is unchanged.

## Note (2026-12-13)

Each wheel now turns on its own steering joint (ADR 0020). Skid steering turned the robot
at 55 to 71 % of the command on flat ground and on slopes of 10 degrees and more locked
it facing up or down the slope. The four wheels at the corners and their friction stay;
the odometry consequences above no longer apply, since there is no wheel odometry.
