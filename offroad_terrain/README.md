# offroad_terrain

Robot-centric terrain map from point clouds, ported from ros2_offroad_follower.

| Layer | Meaning |
|---|---|
| `elevation` | Height of each 0.15 m cell (the highest point seen in it), in the odom frame |
| `slope` | Slope from neighboring cells, rad |
| `step` | Largest height difference to a neighbor within 2 cells, m; includes drops |
| `drop` | Ground that must fall away behind an edge, inferred from rays passing over it, m |
| `seen` | When the cell was last observed, s |

The map is 12 x 12 m around the robot and forgets cells not seen for 10 s. Points are
kept within a height band relative to the robot (`min_relative_z`, `max_relative_z`), so
the map works at any elevation.

| Part | Use |
|---|---|
| `terrain_mapper` (library) | The computation, without ROS |
| `terrain_map_node` | Point clouds in (`/terrain_camera/points`), `/terrain/grid_map` and `/terrain/elevation_points` out |

```bash
ros2 launch offroad_worlds world.launch.py
ros2 launch offroad_terrain terrain_map.launch.py
```

## Tests

- `test/test_terrain_mapper.cpp`: flat ground, a 20 degree ramp, a ledge, the robot's
  own body, any elevation, forgetting old cells, following the robot, a drop behind a
  ledge, and a gentle downhill that is not a drop.
- `test/test_terrain_accuracy.launch.py`: on the real terrain the map matches the DEM
  (median error under 5 cm, 95th percentile under 15 cm; measured 1.3 and 2.5 cm).

## Not yet

- People and other obstacles become terrain, since each cell keeps its highest point
  (known issue #4). Phase 0.6c2 separates them into an obstacle layer.
