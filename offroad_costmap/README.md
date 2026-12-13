# offroad_costmap

Nav2 costmap layer that turns the terrain map (`offroad_terrain`, `/terrain/grid_map`)
into costs. Ported from ros2_offroad_follower, which read only slope and step.

| Cell | Cost |
|---|---|
| Obstacle (a person, a tree), seen or not | 254, lethal |
| Step of 0.15 m or more, including drops inferred behind an edge | 254, lethal |
| Any other cell whose ground was not seen | left to Nav2 |
| Slope of 35 degrees or more | 254, lethal |
| Slope between 10 and 35 degrees | 1 to 252, rising with the slope |
| Gentler ground | 0, free |

The thresholds and their reasons are in
[ADR 0007](../docs/adr/0007-traversability-thresholds.md) and
[ADR 0015](../docs/adr/0015-steep-trail.md), which raised them from 25 degrees and 0.1 m
so that the robot can drive the trail's steep sidehill stretches, and
[ADR 0016](../docs/adr/0016-go2-slope-capability.md), which raised the slope to 35
degrees once the stand-in held 40. The layer writes the highest
cost of its own and the layers below it, and treats 255 (no information) as no cost yet.

| Part | Use |
|---|---|
| `terrainCost` (library `terrain_cost`) | The rules above, without ROS |
| `offroad_costmap::TerrainCostmapLayer` | The Nav2 plugin |
| `config/costmap.yaml` | A local costmap with the terrain and inflation layers |

Parameters of the layer: `grid_map_topic`, `slope_start_deg`, `slope_lethal_deg`,
`lethal_step_m`, `enabled`.

```bash
ros2 launch offroad_worlds world.launch.py
ros2 launch offroad_terrain terrain_map.launch.py
ros2 launch offroad_costmap costmap.launch.py
```

`/costmap/costmap` (OccupancyGrid) can be shown in RViz; `/costmap/costmap_raw` holds
the Nav2 cost values.

## Tests

- `test/test_terrain_cost.cpp`: the rules.
- `test/test_costmap_layer.launch.py`: the plugin inside a Nav2 costmap, fed a terrain
  map with one patch of each kind of cell. It also checks unseen cells while the costmap
  tracks unknown space, which caught the layer hiding behind 255.

## Limits

- Unseen ground is free in the default local costmap. Hidden drops are the exception:
  the terrain map infers them and they are lethal.
- Steps compare adjacent cells, so slope and step share one budget: on a 20 degree
  slope a bump of about 2 cm is lethal. This suits the noise-free simulated camera, not
  a real one (ADR 0007).
- The costmap remembers nothing outside the 12 x 12 m terrain map: cells it leaves are
  cleared.
- The thresholds fit the wheeled stand-in (ADR 0003, ADR 0016, ADR 0020), not Go2.

## Build

Built as Release unless a CMake build type is given: without optimization the Eigen
code runs about 14 times slower, and the terrain map fell behind the simulation (ADR
0013, note of 2026-12-08).
