# Large-map simulation speed

Status: passed (2026-12-03)

## Question

The requirements (docs/requirements/team_following.md) call for a trail of about 150 m
(the leader walks 4 minutes at 0.6 m/s), so the map is about 200 × 40 m. The experiment
plan is about 21 hours of simulated time. Can this machine simulate that map with four
people and the robot's render sensors at a useful speed?

Acceptance threshold: sim time advances at least 0.5 s per wall-clock second, with no
stalls.

## Setup

| Item | Value |
|---|---|
| Host | Apple Silicon, OrbStack, arm64 container, 12 CPUs |
| Software | ROS 2 Jazzy, gz-sim 8.15.0, Mesa 25.2.8 llvmpipe, `ogre2` via EGL |
| Terrain | Synthetic 200 × 40 m heightfield, about 3 m of relief, written as a triangle mesh. Fine: 0.156 m grid (the previous project's density), 655,360 triangles. Coarse: 0.3125 m grid, 163,840 triangles. |
| People | Four textured walking-person meshes (leader + three members), driven in circles |
| Sensors | A rig with the previous robot's render sensors, all at 10 Hz: 360° gpu_lidar (360 × 16), 320 × 240 RGB-D camera, 160 × 120 downward depth camera |
| Subscriptions | `ros_gz_bridge` subscribes the sensors for the whole run |
| Physics step | 4 ms |

The terrain is a stand-in: the project's terrain generator is ported in a later PR. The
worlds are not committed for the same reason.

## How speed is measured

Speed is sim seconds per wall-clock second, taken from the `sim_time` and `real_time`
fields of `/world/<name>/stats` at the start and end of a window: 120 s for the
configuration comparisons, and the whole run for the 40-minute run. Runs use
`<real_time_factor>0` (no upper limit), so the number shows the headroom above real time.

Two things made earlier readings wrong:

- **Gazebo renders a sensor only while something subscribes to it.** A run without
  subscribers measures physics and scene updates only (44.9× real time on the fine map).
  The real stack subscribes every sensor through the bridge, so the tests do the same.
- **The `real_time_factor` field covers only the last physics step**
  (`SimulationRunner.cc` in gz-sim 8), and stats are published at most 10 times per
  second. A step that waits for a sensor to render is slow and the steps between are
  fast, so single readings swing widely: one reading showed 0.06 while sim time was
  advancing at 0.58.

## Results

All sensors subscribed, 120 s per configuration.

| Configuration | Sim s per wall s |
|---|---|
| 40 × 40 m, fine grid (131,072 triangles) | 3.48 |
| 200 × 40 m, coarse grid | 1.63 |
| 200 × 40 m, fine grid | 0.58 |
| Fine grid without the lidar | 1.63 |
| Fine grid without the RGB-D camera | 0.87 |
| Fine grid without the downward depth camera | 0.64 |
| Fine grid, no subscribers | 44.9 |

Cost follows the number of triangles rendered, times the number of render passes. The
360° lidar renders the scene in several directions per scan, so it costs the most.

### Splitting the terrain visual into tiles

The terrain was one mesh, so every render pass drew all of it as soon as any part was
in view. Splitting the visual into 80 tiles of 10 × 10 m (same triangles, shared edge
vertices) lets the renderer skip tiles outside the view and the far clip. Collision keeps
the single mesh, so the robot cannot catch on tile edges.

| Configuration (same session) | Single mesh | Tiles |
|---|---|---|
| All sensors | 0.58 | 1.73 |
| Without the lidar | 1.31 | 4.69 |

Camera images from a static scene are identical for both worlds: RGB pixel for pixel,
depth with 0 m difference, with several tile edges in view (1.1 to 21.6 m).

### Parallel runs

One simulator uses about one CPU core. Fine grid, single mesh, all sensors:

| Instances | Each | Total |
|---|---|---|
| 1 | 0.58 | 0.58 |
| 2 | 0.56 | 1.12 |
| 4 | 0.53 | 2.12 |

### 40-minute run

Tiled fine map, all sensors subscribed, everything moving, 40 simulated minutes with
`scripts/soak_test.sh`: 2401 sim s in 1388 wall s (1.73), steady across the run
(1.72 to 1.75 per 10 sim minutes), 0 stalls.

## Conclusion

The large map is feasible without changing the requirements. With tiled terrain visuals
one simulator runs at 1.73× real time, above the 0.5 threshold. Tiling goes into the
terrain generator when it is ported. Parallel runs scale almost linearly; tiles combined
with parallel runs have not been measured.

## Limits

- The rig and the people move kinematically, without contacts. The robot's contact
  physics and the ROS nodes (navigation, policy) are not included; measure again once
  the robot is ported.
- The same configuration varies between sessions (fine grid without the lidar: 1.63 in
  one session, 1.31 in another), so comparisons use controls from the same session.
- The grid density and the lidar specification are not decided here. The density depends
  on the smallest obstacle the robot must perceive. The lidar is decided with the
  observation format, because a 360° lidar also senses team members outside the 60°
  camera view.
