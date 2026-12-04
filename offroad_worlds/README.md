# offroad_worlds

Generated off-road terrain and Gazebo worlds.

| Module | Use |
|---|---|
| `terrain.py` | Terrain height as a continuous function of (x, y), from a seed |
| `stl.py` | Write and read binary STL meshes |
| `tiling.py` | Split the visual mesh into tiles, so Gazebo draws only tiles in view |
| `world.py` | Write `world.sdf`: one collision mesh, visual tiles |
| `generate.py` | Command line (`generate_world`) |

The height is a sum of cosine waves, so a seed defines the terrain at every point and the
mesh resolution only changes how densely it is sampled. The spawn point (0, 0) is at
height 0.

```bash
ros2 run offroad_worlds generate_world --out /tmp/offroad_world --seed 0
ros2 launch offroad_worlds world.launch.py seed:=0            # Gazebo and the robot
ros2 launch offroad_worlds world.launch.py tile_size:=0       # one visual mesh, no tiles
```
