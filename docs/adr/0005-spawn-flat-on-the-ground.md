# 0005. Start the robot flat on the ground

Status: Accepted
Date: 2026-12-04

## Context

The robot was spawned level, with base_footprint 5 cm above the ground at the spawn
point, and fell onto the terrain. On flat ground and on plane slopes up to 25 degrees
this worked. On the real terrain (ADR 0004) it tipped over at the spawn point, where the
ground slopes 13.6 degrees.

Facts, with the robot spawned level and facing along the trail:

- At the start, the bottoms of the four wheels were -0.001, 0.042, 0.100 and 0.138 m
  above the ground: one wheel started 1 mm inside the ground, the others hung up to
  14 cm above it.
- The robot tilted 30 degrees after 0.7 s, rolled past 150 degrees after 2 s and came to
  rest on its side 1.8 m downhill.
- Its center of mass is 0.382 m above base_footprint, with the wheels 0.22 m from the
  center, so it tips over statically at about 30 degrees.

Experiments at the same spawn point:

| Spawn | Lowest wheel clearance | Result |
|---|---|---|
| Level, 0.05 m (the original) | -0.1 cm (inside the ground) | tipped over |
| Level, 0.052 m | 0.1 cm | tipped over |
| Level, 0.10 m | 4.9 cm | tipped over, faster |
| Parallel to the ground, 2 cm above it | about 2 cm, all four wheels | settled at 13.8 degrees and stayed |

With no wheel inside the ground the robot still tipped over, so the cause was not the
1 mm overlap. Dropped level, it lands on one wheel first and turns about it while the
others fall; when they touch down it is still rotating, and the rotation carries it past
the tipping angle. The higher the drop, the faster it went over. On a plane slope through
the spawn point the uphill wheels start inside the ground instead, and the robot did not
tip, which also points to the uneven landing.

## Options

### A. Start parallel to the ground

Fit a plane to the ground under the four wheels, set roll and pitch from it, and place
the lowest wheel a small margin above the ground. All four wheels touch down together.

### B. Only spawn where the ground is nearly flat

Keeps the level spawn. But it limits where the robot can start, and real start points,
such as the leader's position on a trail, are often on slopes.

### C. Drop from as low as possible

Reduces the speed at touchdown, but the wheels still land one at a time on uneven
ground, and the experiments show the robot tips over even from 1 mm.

## Decision

Use A. The robot tipped over because the fall from the spawn pose already set it up to
tip; it was not a problem of the robot itself. Starting with all four wheels on the
ground removes the fall, works at any start point, and is what a real robot placed on a
slope would look like.

## Consequences

- `offroad_worlds/spawn_pose.py` computes the pose from the terrain;
  `offroad_description/launch/spawn.launch.py` takes `roll` and `pitch`;
  `world.launch.py` takes the start `x`, `y`, `yaw` and uses the computed pose.
- Every spawn on terrain should go through `aligned_pose`. Scripts that place the robot
  elsewhere, such as scenario resets, need it too.
- `spawn_pose.py` repeats the wheel positions (+/-0.22 m) from the robot description.
  If the stand-in changes, both must change.
- `test_world_launch.py` checks that the robot stays upright and in place for 10 s on the
  real terrain. With a level spawn it fails (tilt 93 degrees).
