# offroad_worlds

Generated off-road terrain and Gazebo worlds.

| Module | Use |
|---|---|
| `dem.py` | Real terrain from a DEM, cut along a trail (default; ADR 0004) |
| `terrain.py` | Synthetic terrain: height as a continuous function of (x, y), from a seed |
| `spawn_pose.py` | Start pose that puts the robot flat on the ground, all wheels down |
| `stl.py` | Write and read binary STL meshes |
| `tiling.py` | Split the visual mesh into tiles, so Gazebo draws only tiles in view |
| `world.py` | Write `world.sdf`: one collision mesh, visual tiles |
| `generate.py` | Command line (`generate_world`) |

The default terrain is a 200 x 40 m strip along Weasel Trail, Hubbard Brook, New
Hampshire, from USGS 3DEP 1 m lidar, with the trail line from OpenStreetMap
(`offroad_worlds/data/weasel_trail_c/`, sources and licenses in its README). The
synthetic terrain is a sum of cosine waves from a seed. Both are functions of (x, y), so
the mesh resolution only changes how densely they are sampled, and both are at height 0
at the origin.

```bash
ros2 run offroad_worlds generate_world --out /tmp/offroad_world
ros2 launch offroad_worlds world.launch.py                      # real terrain and the robot
ros2 launch offroad_worlds world.launch.py x:=20 yaw:=1.57      # start elsewhere
ros2 launch offroad_worlds world.launch.py terrain:=synthetic seed:=3
ros2 launch offroad_worlds world.launch.py tile_size:=0         # one visual mesh, no tiles
```
