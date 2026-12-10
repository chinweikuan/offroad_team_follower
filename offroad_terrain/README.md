# offroad_terrain

Robot-centric terrain map from point clouds, ported from ros2_offroad_follower.

| Layer | Meaning |
|---|---|
| `elevation` | Height of each 0.15 m cell, in the odom frame: the mean of the latest scan's points in it (`cell_height: mean`, ADR 0015), or their highest (`max`) |
| `slope` | Slope of the least-squares plane over 5 x 5 cells (ADR 0019), rad |
| `step` | Largest height difference to an adjacent cell, less the local rise (ADR 0019), m; includes drops |
| `drop` | Ground that must fall away behind an edge, inferred from rays passing over it, m |
| `seen` | When the cell was last observed, s |
| `obstacle` | Highest point of a cell that rises more than 0.5 m above the local ground (a person, a tree), m |
| `obstacle_seen` | When the obstacle was last observed, s; obstacles are forgotten after 3 s |

The map is 12 x 12 m around the robot and keeps a cell until it leaves the map
(ADR 0016; `max_cell_age_sec` can set an age limit). Points are
kept within a height band relative to the robot (`min_relative_z`, `max_relative_z`), so
the map works at any elevation.

| Part | Use |
|---|---|
| `terrain_mapper` (library) | The computation, without ROS |
| `classifyObstacleCells` | Which cells of a scan are obstacles rather than terrain (known issue #4) |
| `terrain_map_node` | Point clouds in (`/terrain_camera/points`); `/terrain/grid_map`, `/terrain/elevation_points` and `/terrain/obstacle_points` out |

```bash
ros2 launch offroad_worlds world.launch.py
ros2 launch offroad_terrain terrain_map.launch.py
```

## Tests

- `test/test_terrain_mapper.cpp`: flat ground, a 20 degree ramp, a ledge, the robot's
  own body, any elevation, forgetting old cells, following the robot, a drop behind a
  ledge, and a gentle downhill that is not a drop; against the local slope (ADR 0019):
  cells offset by up to 4 cm on a 28 degree slope make no false step or slope (the raw
  differences do), a ledge on that slope is still a step, slopes keep their angle.
- `test/test_terrain_accuracy.launch.py`: on the real terrain the map matches the DEM
  (median error under 5 cm, 95th percentile under 15 cm; measured 1.3 and 2.5 cm).

Obstacles: a cell whose highest point rises more than `obstacle_height` above the lowest
point within `obstacle_ground_radius_cells` is an obstacle. It goes to the obstacle layer,
not the elevation, so a person leaves no block in the terrain; it clears as soon as the
ground there is seen free, or after `obstacle_max_age_sec` out of view.

- `test/test_obstacle_classifier.cpp`: the classifier's requirements.
- `test/test_person_obstacle.launch.py`: a person 3 m ahead on the real terrain is an
  obstacle and leaves the elevation at the true ground.

## Limits

- Objects lower than `obstacle_height` (0.5 m), such as a crouching person, a dog or a
  fallen log, stay terrain. The step and slope layers see them, but a moving one leaves
  its height in the elevation until the ground there is seen again or the cell leaves
  the map. The simulation has none.
- With a real robot's drifting position, old cells would sit in the wrong place; the
  simulation uses the true pose (ADR 0006).
- Only the height above the local ground counts, not whether the robot fits underneath:
  a branch between 0.5 m and `max_relative_z` (2.5 m) above the robot is an obstacle
  even if the robot could pass below it.
- On top of a ledge higher than 0.5 m, cells within `obstacle_ground_radius_cells` of
  the edge see the low ground and become obstacles. The ledge is impassable either way,
  but these obstacle cells are not objects.

## Build

Built as Release unless a CMake build type is given: without optimization the Eigen
code runs about 14 times slower, and the terrain map fell behind the simulation (ADR
0013, note of 2026-12-08).
