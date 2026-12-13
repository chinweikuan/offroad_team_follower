# 0020. Four-wheel steering for the simulation stand-in

Status: Accepted
Date: 2026-12-13

## Context

In the phase 2.d episodes (ADR 0018) the robot turned at a median of 30 to 40 % of the
commanded turn rate with both the teacher's and the baseline's inputs, and under a
quarter of it half the time when the command was 0.8 rad/s or more. The baseline, which
follows the leader's footprints, asks for large turns far more often (about 5,900 rows
against 320 with the true trail), so it suffered more: in S3 100000 the robot could not
turn and slowed until the member behind passed it, and in S7 100002 it ran into terrain.
Go2 turns in place on a slope; the stand-in, which moves its body in simulation
(ADR 0003), did not.

The stand-in steered by skid steering: four fixed wheels, Gazebo's DiffDrive turning the
left and right pairs at different speeds. Turning drags the wheels sideways over the
ground. On plane slopes, with the robot placed across the slope and each command held
for 6 s (`turn_probe.py`, not in the repository):

| Ground | Turn achieved / commanded |
|---|---|
| Flat | 55 to 71 % |
| 10 degrees | 0 to 62 %, mostly under 30 % |
| 20 degrees | 0 to 52 %, mostly 0 |

On slopes the robot turned until it faced up or down the slope and then locked there:
commanded to turn in place at 1.0 rad/s on 20 degrees, it did not turn and slid
downhill at 0.22 m/s. The wheels on one side gripped and carried the body along the
slope, the other side's slipped, and the body did not turn. The lock was the same with a
DiffDrive track of twice the real one, a wheelbase of 0.38 or 0.34 m instead of 0.44 m,
spherical instead of cylindrical wheel collisions, and a 1 ms step instead of 4 ms: it
is how skid steering balances on a slope, not a parameter or numerical artifact.
Shortening the wheelbase also broke ADR 0016's 40 degree hold (slid 11.9 m and 65.9 m).

## Options

### A. Low sideways friction on the wheels

Friction 1.5 along the wheel and 0.5 across, like an omnidirectional wheel. 92 % of the
command on flat ground and 10 degrees. Across a slope the wheels' sideways friction is
all that holds the robot: from about 27 degrees it slides, and holding 40 degrees needs
at least 0.84. The trail has 30 degree stretches, and ADR 0016 requires 40.

### B. Four-wheel steering (swerve)

Each wheel on its own steering joint, turned toward the direction its corner moves, so
no wheel is dragged sideways and friction stays high in every direction. More work: a
Gazebo plugin in place of DiffDrive, since the acceleration limit (ADR 0015) has to act
every simulation step, which a node outside the simulator cannot do at 17 to 23 times
real time.

### C. Move the body by velocity control

Gazebo's VelocityControl sets the body's velocity, as a gait controller tracks a
velocity command. It bypasses the wheels' contact with the ground: the robot would climb
what it cannot and never slide or stick, and the terrain metrics and the safety filter's
terrain interventions would lose their meaning.

### D. Keep skid steering and record the limit

The comparison of methods would measure the stand-in's turning more than the methods:
the more a method turns, the more it loses.

## Decision

**B.** It is the only option that turns as commanded on slopes and holds 40 degrees.
`SwerveDrive` (`offroad_description/src/swerve_drive.cpp`) takes the same command as
DiffDrive, a speed and a turn rate on `/cmd_vel`, and limits it as DiffDrive did
(1 m/s² up and down, -0.5 to 1.0 m/s, +-1.5 rad/s). Every step, for each wheel at
(x, y), whose rim must move at (v - w y, w x):

- the steering angle is that direction, kept within +-90 degrees by rolling backward
  beyond it, so a wheel never turns more than a quarter turn; below 1 mm/s the wheel
  keeps its angle;
- the steering joint turns toward it at 10 times the error, at most 6 rad/s;
- the wheel rolls at that speed times the cosine of the steering error, zero from a
  quarter turn off, so that a wheel still turning does not drag the body sideways.

The controllers still command only speed and turn rate, so the robot moves as before,
forward and turning, never sideways. Go2 can step sideways too; no method here uses it.

On the same plane slopes, the plugin:

| Ground | Turn achieved / commanded |
|---|---|
| Flat | 99 to 107 % |
| 10, 20 and 30 degrees | 98 to 101 % |
| 40 degrees, standing facing up, down and across | does not move |

## Consequences

- Episodes, S1 to S7 with seeds 100000 to 100002, against the same batches with
  DiffDrive. The median of achieved over commanded turn rate went from 0.3 to 0.4 to
  0.94 to 0.97.

  | | rules_rpp, DiffDrive | rules_rpp, swerve | baseline_rpp, DiffDrive | baseline_rpp, swerve |
  |---|---|---|---|---|
  | In range | 0.921 | 0.921 | 0.918 | 0.925 |
  | Blocking | 0.87 s | 0.76 s | 2.66 s | 1.56 s |
  | RMS jerk | 0.454 | 0.438 | 0.759 | 0.562 |
  | Steering reversals per minute | 0.12 | 0.13 | 3.44 | 4.07 |
  | Robot-caused close time | 0 | 0 | 0.94 s | 0.48 s |
  | Terrain interventions | 1 | 3 | 2 | 2 |

  The baseline's figures are after the path fix below. Jerk improved in all 21 of its
  episodes. Its steering reversals rose in 19: the robot now follows the leader's
  sideways drift, where before it could not turn fast enough to. The rule program's
  terrain interventions with the true trail rose from 1 to 3, each 0.1 to 0.4 s long,
  none stopping the robot.
- Turning well uncovered a bug in the baseline's path (ADR 0018, note of 2026-12-13): in
  S3 a leader stepping aside and turning back in three turns of about 60 degrees laid the
  path back over itself, and the robot reversed for 85 s in one episode and stuck in
  another. With skid steering the same episodes happened not to trigger it.
- Robot-caused close time is sensitive to a single row: in 4 of the baseline's episodes,
  one row in which the robot rolled back 0.04 to 0.09 m/s on a slope while standing or
  starting made a whole stretch of a member standing 1.3 m behind count as robot-caused,
  where the run before the path fix had the same distances and no such row. Such rows
  were as common with DiffDrive (12 of 21 episodes, up to 0.22 m/s). Left for the
  thresholds of phase 2.f.
- There is no wheel odometry: DiffDrive's `/wheel_odom`, kept for later (ADR 0006), is
  gone. The state estimate is still the true pose. Adding drift later (ADR 0006,
  external validity) would model it directly.
- Each corner has a steering link of 0.1 kg; `test_urdf.py` counts them in the stand-in's
  extra mass. The plugin is built in `offroad_description` and found through
  `GZ_SIM_SYSTEM_PLUGIN_PATH`, which sourcing the workspace sets; `world.launch.py` and
  the package's own launch tests set it as well.
- `test_turn_on_slope.launch.py` turns the robot across a 20 degree slope, in place at
  0.8 rad/s and driving at 0.4 m/s while turning at 0.4 rad/s, and requires 90 % of the
  command. Skid steering fails it.
- ADR 0003's four wheels at the corners stand; their steering is superseded by this
  record. Its odometry consequences no longer apply.
- The rule program's yield, which moves aside by driving forward while turning
  (ADR 0018), is unchanged: the controllers cannot command sideways motion.
