# 0007. Traversability thresholds for the costmap

Status: Partly superseded by 0015 (the step threshold) and 0016 (the slope threshold)
Date: 2026-12-05

## Context

The terrain layer (`offroad_costmap`) turns the terrain map into Nav2 costs. The
baseline plans with them, and so does any method that hands goals to Nav2, so the
thresholds decide where the robot may drive. They belong to the four-wheel skid-steer
stand-in (ADR 0003), not to Go2, which climbs much steeper slopes and higher steps.

What we measured on the stand-in:

- Center of mass 0.382 m high; it tips over statically at about 30 degrees.
- It holds still across a 25 degree slope (the regression test `test_slope.launch.py`),
  slides slowly at 30 degrees and slides away at 35 degrees.
- Wheel radius 0.1 m.

The terrain map gives, per 0.15 m cell: slope, step (largest height difference to
nearby cells, with inferred drops behind edges added), and an obstacle layer for people
and other tall objects.

A first run on the real terrain (ADR 0004) found that the step layer counted ordinary
slopes as steps. It compared each cell with cells up to 2 away, 0.42 m diagonally; over
that distance a 12 degree slope rises about 0.09 m, and with each cell keeping its
highest point that passed the 0.1 m lethal step. On the DEM at 0.15 m:

| | Slope >= 25 deg | Step >= 0.1 m, cells 2 away | Step >= 0.1 m, adjacent cells |
|---|---|---|---|
| Whole strip (median slope 17.7 deg) | 11.1 % | 69.5 % | 3.9 % |
| Within 1 m of the trail (median 13.3 deg) | 5.5 % | 49.3 % | 0.3 % |

Half the trail was lethal.

## Options

### Thresholds

- Slope cost starts at 10 degrees, as in ros2_offroad_follower (11 degrees), so that the
  planner prefers gentler ground.
- Slope is lethal from 25 degrees: the steepest slope the stand-in was shown to hold,
  5 degrees below sliding and tipping.
- A step is lethal from 0.1 m, the wheel radius.
- Drops: a separate threshold (0.2 or 0.3 m) was considered. The terrain map already adds
  inferred drops to the step layer, so any drop of 0.1 m or more is lethal through the
  step threshold, and a separate drop threshold would never act.
- Obstacles are always lethal.

### How steps are measured

#### A. Adjacent cells only

Compare each cell with its 8 neighbors (0.15 m, 0.21 m diagonally). A slope alone rises
0.1 m over 0.21 m only at about 25 degrees, the lethal slope, so the two rules agree. A
0.1 m ledge on flat ground is still found, since two adjacent cells differ by 0.1 m. One
parameter. Weakness: slope and step share one budget, so on a 20 degree slope a bump of
only about 2 cm becomes lethal; and a single noisy cell can become lethal.

#### B. Height above a plane fitted to nearby cells

Fit a plane to the cells around each cell and count only what sticks out of it. This
separates slopes from steps and averages out noise. But the ledge itself tilts a plane
fitted over a few cells, so only part of its height sticks out, and a 0.1 m ledge can
pass as a moderately steep slope. Needs a window size with no natural choice, and new
tests.

#### C. A plane fitted under the whole robot

Fit a plane to the cells under the robot's footprint and read tilt (the plane), step
(the largest deviation from it) and roughness (the spread of deviations), as planetary
rovers do (GESTALT, Goldberg, Maimone and Matthies, 2002). The footprint is large enough
that a ledge does not tilt the plane much. Much more computation, and the result depends
on the robot's heading, which a Nav2 costmap with one value per cell cannot express.

### Unseen cells

The layer can leave them to Nav2 (free by default in a rolling local costmap) or mark
them unknown (255). Marking them unknown is more honest, but the terrain camera looks
only forward and the robot's own body hides the ground under it, so most of the
costmap would be unknown, and Nav2's controllers can treat unknown as collision.

## Decision

Thresholds: slope cost from 10 degrees, lethal from 25 degrees; steps lethal from
0.1 m; no separate drop threshold; obstacles lethal. Measure steps between adjacent cells
(A): it agrees with the slope threshold, keeps one parameter and finds real ledges, and
the simulated depth camera has no noise, so A's main weakness does not arise. Leave
unseen cells to Nav2; hidden drops, the dangerous kind of unseen ground, are inferred
and marked.

## Consequences

- On the DEM, 0.3 % of the trail is lethal through steps instead of 49 %; in the simulation
  the trail ahead of the spawn costs about 35 (a 12 degree slope).
- The terrain map has a new parameter, `step_cells` (1); `neighbor_cells` (2) still
  serves the slope.
- On a real sensor, A should be replaced by C or joined by a roughness layer (B), as
  ETH's traversability estimation combines slope, roughness and step height (Wermelinger
  et al., 2016). The results here assume a noise-free depth camera.
- The costmap does not know about unseen ground. Revisit when the observation ADR
  (phase 0.7) fixes the sensors, if more of the surroundings become visible.
- The thresholds are for the stand-in. A legged robot would need new ones.
