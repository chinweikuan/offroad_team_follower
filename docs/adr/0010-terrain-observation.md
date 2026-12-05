# 0010. Terrain in the observation: a coarse costmap around the robot

Status: Accepted
Date: 2026-12-05

## Context

The learned policies output velocity commands (ADR 0008), so they no longer get terrain
avoidance from Nav2's planner. The safety filter stops them only at lethal cells; it
cannot make them prefer a gentle slope to a steep one, or plan around a ledge before
reaching it. A policy that cannot see the terrain would lean on the filter, stop and
start, and score badly on smoothness, while the baseline and the teacher see the terrain
through Nav2. So the observation needs the terrain. The question is its form.

What a real robot has: its own sensors build a map as it moves, from point clouds and
its pose, into an elevation map and then traversability or costs. ANYmal does this with
elevation_mapping (Fankhauser et al., 2018; elevation_mapping_cupy, Miki et al., 2022),
Spot's SDK serves local grids of terrain height and no-step areas, and Nav2's costmap is
the standard on wheeled robots. Learned navigation policies that read such maps and output
velocity commands have run on real legged robots (for example Lee et al., 2024). In this
project the terrain camera, the terrain map (`offroad_terrain`) and the costmap
(`offroad_costmap`) are that pipeline, without sensor noise and pose drift (ADR 0006,
ADR 0007).

The costmap is 12 x 12 m at 0.15 m, 80 x 80 cells. The terrain camera looks only ahead,
so most cells behind and beside the robot were never seen.

## Options

### A. No terrain

The policy relies on the safety filter. The problems above.

### B. Elevation around the robot

Raw heights, as legged locomotion policies use for foot placement (Miki et al., 2022).
The most information, but the policy must learn from heights alone what is dangerous,
which needs more data than imitation learning will have here, and a 2D simulator would
have to produce believable elevation.

### C. A coarse costmap

The costmap, reduced in resolution. The danger is already computed (ADR 0007). Small, and
easy to produce in a 2D simulator. It loses detail, such as which way a slope faces.

### D. C plus a path hint

C, plus the next few points of the path Nav2 would plan. Imitation would be much easier,
but the policy could learn mostly to follow the path, and good results would be hard to
credit to learning rather than to Nav2.

## Decision

C for the main experiments:

- 16 x 16 cells of 0.75 m, the 12 x 12 m around the robot, rotated with the robot so that
  ahead is always the same direction. One cell is about the size of the robot.
- Two channels:
  1. The highest cost among the costmap cells it covers, so a narrow ledge is not
     averaged away.
  2. The fraction of those cells that were seen, so the policy can tell safe ground from
     unknown ground.

D is the first ablation: the same training and evaluation with the path hint added
show how much a planner's hint is worth. Run only if time allows.

## Consequences

- The safety filter keeps reading the full-resolution costmap. The coarse grid guides
  the policy; the filter keeps it safe.
- The teacher plans on the perfect terrain map (requirements, section 3) and does not
  need this grid; the student and the baseline see only their own terrain map.
- A 2D simulator can compute the same grid from the DEM of the real terrain (ADR 0004),
  so the 2D and Gazebo observations match in format and terrain, and the gap between
  them comes from dynamics and from what the robot has seen.
- Real maps are noisier, drift with the pose and arrive with a delay. These belong to the
  robustness experiments with the rest of external validity.
