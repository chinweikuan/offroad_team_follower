# 0002. Terrain mesh spacing

Status: Accepted
Date: 2026-12-04

## Context

The terrain is a triangle mesh sampled on a square grid (`offroad_worlds`). The grid
spacing sets the number of triangles, and with CPU rendering, the number of triangles
drawn per sensor frame sets the simulation speed (docs/verification/large_map_rtf.md).
The visual mesh is split into 10 x 10 m tiles, so sensors draw only the tiles in view;
collision uses one mesh.

The height is a continuous function, so a coarser grid samples the same surface less
densely. That makes the spacings below directly comparable.

### Speed

Measured 2026-12-04 in the development container: the 200 x 40 m map, the robot
spawned with all its sensors bridged to ROS, real-time cap off, 120 s each, one
simulator. Values are simulated seconds per wall-clock second.

| Spacing | Triangles | One visual mesh | 10 m tiles |
|---|---|---|---|
| 0.3125 m | 164 k | 1.54 | 3.45 |
| 0.15625 m | 655 k | 0.43 | 1.40 |

The requirements estimate about 21 hours of simulated time for all experiments
(docs/requirements/team_following.md, section 6). With tiles, that is about 6 hours of
wall-clock time at 0.3125 m and about 15 hours at 0.15625 m, on one simulator.

### Accuracy

Difference between the mesh and the height function, at 200,000 random points:

| Spacing | Mean | 99th percentile | Max |
|---|---|---|---|
| 0.3125 m | 1.9 mm | 7.3 mm | 13.5 mm |
| 0.15625 m | 0.5 mm | 1.8 mm | 3.6 mm |

For scale, the drive wheels of the simulated robot have a radius of 100 mm, and the old
project's terrain map used 0.15 m cells.

### Features smaller than the grid

The mesh spacing limits only the terrain mesh. Rocks, steps and similar features can be
separate models with their own meshes, placed on the terrain at any level of detail.
Features that belong to the terrain surface itself, such as a scarp (a steep
drop-off), would need the height function to include them and a finer mesh near them.

## Options

### 0.3125 m
- Speed: 3.45 simulated seconds per wall-clock second
- Accuracy: Max difference 13.5 mm
- Cost: Features in the terrain mesh smaller than 0.3125 m cannot be represented

### 0.15625 m
- Speed: 1.40 simulated seconds per wall-clock second
- Accuracy: Max difference 3.6 mm
- Cost: 2.5 times longer wall-clock time

## Decision

Use 0.3125 m as the grid spacing. Its largest error, 13.5 mm, is small next to the
100 mm wheel radius. Small features that matter more, such as rocks or steps, can be
placed on the terrain as separate models. In addition, the real terrain that will replace
the synthetic one has a resolution of 1 m, so a finer grid would not add terrain
information. The loss of accuracy is therefore acceptable, and the shorter wall-clock
time benefits the project as a whole.

## Consequences

- Wall-clock time for the experiments falls by about 60 %, which speeds up the
  research.
- A scarp becomes a slope at least one cell (0.3125 m) wide, because the mesh can only
  join neighboring vertices with straight edges. If a scenario needs scarps, such as the
  drop-off cases in known issues #5 and #10 of ros2_offroad_follower, add them to the
  height function and refine the mesh only near them, not across the whole map.
- The current terrain parameters (`feature_length` 8 m, `height_std` 0.6 m) are
  provisional. On a 5 m grid, the terrain is much gentler than real forested mountain
  terrain: median slope 5.6 degrees, against 15.7 degrees for the 1 m lidar around
  Weasel Trail at Hubbard Brook, New Hampshire, computed the same way. On a 1 m grid
  the two are similar (13.8 and 16.1 degrees). The real terrain is one large hillside
  with small relief on it; the synthetic terrain only has hills about 8 m across.
- The next change replaces the synthetic terrain with a real elevation model: USGS 3DEP
  1 m lidar (public domain) around Weasel Trail at Hubbard Brook, with the trail route
  from OpenStreetMap (ODbL, attribution required). It is resampled to this grid.

## Sources

- USGS 3DEP 1 m DEM, tile `USGS_1M_19_x28y488_NY_NH_Gaps_D24`; all 3DEP products are
  public domain: https://www.usgs.gov/3d-elevation-program
- Gillin et al. (2015), "Evaluation of lidar-derived DEMs through terrain analysis and
  field comparison", Photogrammetric Engineering & Remote Sensing. Slopes at 75 field
  sites in forested catchments at Hubbard Brook: median about 29-30 % (16-17 degrees)
  for DEMs of 1 to 10 m.
  https://research.fs.usda.gov/treesearch/download/48585.pdf
