# Mesa llvmpipe anisotropic-filtering hang

Status: passed (2026-11-09); corrected and rerun (2026-12-03)

## Correction (2026-12-03)

The first run below rendered far less than it claims. Gazebo renders a sensor only
while something subscribes to it, and the first version of `scripts/soak_test.sh` only
took one camera image every 10 s. The lidar and the downward depth camera never
rendered, and the RGB-D camera rendered only briefly, so the code path behind the hang
was barely exercised. Its `mean RTF` values came from the stats `real_time_factor` field,
which covers only the last physics step (see docs/verification/large_map_rtf.md).

Rerun with the fixed script:

| Item | Value |
|---|---|
| World | 200 × 40 m tiled terrain, four people, the same sensor rig (see large_map_rtf.md) |
| Subscriptions | `ros_gz_bridge` subscribes all four sensor topics for the whole run |
| Engine | `ogre2` (EGL) only; this project does not use `ogre` |
| Length | 40 simulated minutes; the hang depends on rendered frames, which follow sim time |
| Result | 2401 sim s in 1388 wall s, 0 stalls, rate 1.72 to 1.75 per 10 sim minutes |

`MESA_EXTENSION_OVERRIDE` was unset and the anisotropic extensions were exposed. The
conclusion stands for `ogre2`; the `ogre` result below is from the first run only.

If the old bug were still present at the old rate (4 stalls in 45 minutes), a 40-minute
run would miss it with a probability of about 3 % (Poisson, exp(−40 / 11.25)). This
assumes the same trigger rate; the scene differs from the old one (a rig driving in
circles instead of a walking robot), so 3 % is an estimate, not a bound.

The text below is the original note. Its command line is for the first version of the
script, whose second argument was wall minutes and which had no `--subscribe`.

## Background

The previous project (ROS 2 Humble, Gazebo Fortress, Mesa 23.2.1, CPU rendering) froze
sensor rendering a few minutes after anything moved: the real-time factor dropped to 0
and stayed there. A debugger showed the render thread looping inside llvmpipe's
anisotropic texture sampling. When texture derivatives became non-finite, the
loop-iteration count overflowed.

The workaround hid the extension from OpenGL, so OGRE fell back to plain filtering:

```bash
MESA_EXTENSION_OVERRIDE="-GL_EXT_texture_filter_anisotropic -GL_ARB_texture_filter_anisotropic"
```

In a 45-minute run, the freezes went from 4 to 0. Mesa 25.0.0 fixed the root cause
("llvmpipe: Fix overflow issues calculating loop iterations for aniso"); the fix was not
backported to 24.3.x.

## Question

This project's container (docker/) ships Mesa 25.2.8. Does Gazebo Harmonic run for
40 minutes without freezing, with the workaround removed?

## Setup

| Item | Value |
|---|---|
| Host | Apple Silicon, OrbStack, arm64 container, 12 CPUs |
| Software | ROS 2 Jazzy, gz-sim 8.15.0, Mesa 25.2.8 llvmpipe, `MESA_EXTENSION_OVERRIDE` unset |
| World | The previous project's trail world (40 × 40 m terrain mesh, textured walking-person mesh), with plugin names updated for Harmonic, physics step 4 ms |
| Sensors | A sensor rig carrying the same render sensors as the old robot: gpu_lidar, 320×240 RGB-D camera and 160×120 downward depth camera, all at 10 Hz |
| Motion | The rig (0.5 m/s, 0.2 rad/s) and the person (0.4 m/s, −0.15 rad/s) drive in circles for the whole run |
| Duration | 40 minutes per render engine |

The world is not committed here: it belongs to the terrain port in a later PR. The test
is rerun on this project's own world once that exists.

Both render engines were tested. `ogre2` is the engine this project uses (headless via
EGL). `ogre` is the engine the previous project used (under `xvfb-run`).

## Method

`scripts/soak_test.sh` samples every 10 s. A sample counts as a stall when simulation
time did not advance since the previous sample, or when the camera topic
`/rgbd_camera/image` did not publish within 5 s.

```bash
scripts/soak_test.sh <world.sdf> 40 ogre2.csv \
    --check-topic /rgbd_camera/image \
    --drive rig 0.5 0.2 --drive human_leader 0.4 -0.15
# same with --xvfb for the ogre engine
```

## Results

Both runs: `GL_EXT_texture_filter_anisotropic` and `GL_ARB_texture_filter_anisotropic`
were exposed (checked with `glxinfo`), so the code path behind the old hang was available.

| Engine | Samples | Stalls | Sim time after 40 min wall time | Mean RTF per 10 min |
|---|---|---|---|---|
| `ogre2` (EGL) | 235 | 0 | 2400 s | 1.02, 1.01, 1.00, 0.99 |
| `ogre` (xvfb) | 235 | 0 | 2395 s | 0.95, 0.95, 1.01, 0.94 |

Single samples vary (lowest 0.35 for `ogre2`, 0.58 for `ogre`) because each sample is the
instantaneous RTF. Over the whole run, sim time kept pace with wall time, and RTF did not
trend downward. Without the workaround, the previous project stalled about 75 s after
motion started.

## Conclusion

With Mesa 25.2.8, neither engine froze in 40 minutes, with the workaround removed and
the anisotropic extensions exposed. This project does not set `MESA_EXTENSION_OVERRIDE`.
If freezes appear later, first check the Mesa version (`glxinfo -B`); this workaround is
the first thing to try on Mesa < 25.0.

## Limits

- No positive control: the same world was not rerun on Mesa 23.2.1 to show it still
  hangs there. The comparison relies on the previous project's record.
- One 40-minute run per engine. A rare hang could still appear in longer runs.
- The rig drives kinematically, so the views are not exactly those of the old walking
  robot.
