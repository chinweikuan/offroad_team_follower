# 0015. Steep trail: thresholds, cell height and acceleration

Status: Partly superseded by 0016 (the slope threshold) and 0019 (how slope and step are
measured)
Date: 2026-12-08

## Context

The trail crosses a hillside (ADR 0004). Measured on the elevation model along its
center line, it climbs at most 17.5 degrees but leans sideways up to 29.3 degrees, and
2.8 % of it is steeper than 25 degrees in all, in three stretches: 22 to 23 m (26
degrees), 64.5 to 67.5 m (29.7) and 171 to 172 m (25.6). A stretch every episode
crosses lies at 65 m. A real sidehill trail is a near-level tread cut into the slope,
which a 1 m elevation model does not hold.

ADR 0007 made slopes of 25 degrees and steps of 0.1 m lethal. A test method that drives
along the trail's center line at 0.6 m/s through the safety filter (`trail`,
offroad_episode) was stopped in all 10 episodes, at 22 or 64 m. Three things were found
while loosening the thresholds:

1. **Steps stand in for slopes.** A step compares a cell with its 8 neighbors, 0.15 m
   apart, 0.21 m diagonally. On a smooth slope of 25 degrees, diagonal neighbors already
   differ by 0.1 m. Raising only the slope threshold to 30 degrees left the robot
   stopped by steps of 0.10 to 0.18 m, in 5 of 10 episodes for good.
2. **The highest point of a part of a cell.** Each scan set a cell's height to its
   highest point. On a 28 degree slope a 0.15 m cell spans 0.11 m of height, so a scan
   that saw only part of a cell moved its height by up to that much. The cell just ahead
   of the robot, 0.30 to 0.45 m from its center, is always seen in part: points within
   0.45 m are dropped as the robot's own body. Every long stop had its lethal cell there,
   0.36 m ahead, with steps of 0.175 m and slopes of 33 degrees where the elevation model
   has 0.10 m and 29 degrees.
3. **Tipping over backwards.** With the terrain map and costmaps fast enough to follow
   the simulation (ADR 0013, note of 2026-12-08), the robot reached 119 m, where the
   trail climbs 16 degrees and leans 18. When the filter slowed it and let it go, the
   drive jumped from 0 to 0.6 m/s at once, the nose rose and the robot tipped over
   backwards, in 5 to 7 of 10 episodes. Gazebo's drive had no acceleration limit; the
   stand-in's center of mass is 0.38 m high over a 0.44 m wheelbase (ADR 0003).

## Options

### A. Change the thresholds

Make slopes lethal from 30 degrees and steps from 0.15 m. At 0.15 m, diagonal neighbors
on a smooth slope reach the step threshold only at about 35 degrees, above the slope
threshold, so the two rules agree again as ADR 0007 intended. The stand-in tips over
statically at about 30 degrees, so the margin is gone: the trail's steepest stretch,
29.7 degrees, is driven at the limit. Steps of 0.10 to 0.15 m, which a 0.1 m wheel may
not climb, are no longer lethal; the terrain is a smooth elevation model without rocks,
so the simulation does not test this.

### B. Cut a tread into the terrain

Flatten a strip about 1.5 m wide along the trail to a sideways lean under 10 degrees,
keeping its climb. Closest to a real trail, and keeps the thresholds and their margin.
It changes the merged terrain (ADR 0004): the world, the terrain map, the costmaps and
the start poses have to be generated and checked again, about a day of work.

### Cell height

- **Highest point** (so far): keeps a rock smaller than a cell, but varies by up to a
  cell's span on slopes, as above.
- **Mean of the points**: the height at the part of the cell seen; on a whole cell, its
  center. Varies about half as much. Smaller rocks than a cell are averaged down.

### Acceleration

Limit the drive's linear acceleration in the robot model, as real robots do, or smooth
the commands in the safety filter. The robot model is where a real robot's limit lives,
and it holds for every method whatever it sends.

## Decision

**A, with the mean cell height and an acceleration limit of 1 m/s².** Slopes are lethal
from 30 degrees and steps from 0.15 m; a terrain cell's height is the mean of a scan's
points in it; the drive changes speed by at most 1 m/s per second. B stays open if
tipping or sliding shows up in the main evaluation.

Measured with the `trail` method over S1, seeds 100000 to 100019, after the delay fix
(ADR 0013, note of 2026-12-08):

| | 25° / 0.1 m, highest point | 30° / 0.15 m, highest point | 30° / 0.15 m, mean | **Decision** |
|---|---|---|---|---|
| Acceleration limit | none | none | none | **1 m/s²** |
| Episodes | 10 | 10 | 10 | **20** |
| Stopped for good | 10 | 0 | 0 | **0** |
| Tipped over | 0 | 7 | 5 | **0** |
| Ended normally (time or route end) | 0 | 3 | 5 | **20** |
| Past 65 m | 0 | 10 | 10 | **20** |
| Largest tilt, episodes that did not tip | 27.8° | 31.0° | 31.3° | **29.7°**, at 65 m |
| Farthest from the center line, same | 0.39 m | 0.29 m | 0.44 m | **0.18 m** |
| Robot-caused closest approach to a person | 0.71 m | 0.45 m | 0.42 m | **0.51 m**, body to body |

In the episodes with the decision, the robot drove 87 to 141 m. The test method does not
keep its distance from the team, so the filter counted 1 to 156 people interventions per
episode, against 0 to 12 for terrain. 11 of the 20 episodes stopped for terrain for 5 to
11 s, 15 times in all, every time at one of the steep places (22 to 24 m, 65 m, 118 to
119 m), and then drove on. Most of these stops lasted about 10 s, the time after which
the terrain map forgets a cell it no longer sees (`max_cell_age_sec`). That suggests the
lethal cells just ahead were forgotten, not measured flatter, and the robot drove onto
ground the filter no longer knew; this was not checked yet.

The terrain map was also checked against the elevation model at the start: with the mean,
the median error fell from 1.3 to 0.5 cm and the bias from +0.7 to 0 cm.

## Consequences

- ADR 0007's thresholds are replaced; its reasoning about adjacent cells holds with the
  new numbers. Its status becomes "Partly superseded by 0015".
- The robot drives steep sidehills at the stand-in's tipping limit. Tipping over is a
  failure of the episode (ADR 0013) and is reported; if the main evaluation shows it,
  B is the next step.
- Steps of 0.10 to 0.15 m and rocks smaller than 0.15 m pass. The terrain has neither;
  added obstacles would need these numbers revisited.
- The safety filter predicts with the commanded speed, while the robot now takes up to a
  second to change speed: stopping from 0.6 m/s takes 0.18 m. Slowing as the filter does,
  in proportion to the distance left, needs less than 1 m/s², so it keeps up; something
  that appears close ahead can be reached before the robot stops. The closest
  robot-caused approach measured was 0.51 m.
- Stops at the steep places end after about 10 s, probably when the terrain map forgets
  the cells ahead (above). If so, unseen ground being free (ADR 0007) lets the robot
  over ground it had found lethal; this is checked before the main evaluation.
- The `trail` test method stays: it checks terrain changes along the whole route.
- The delays in simulated time decide what the filter sees, so these numbers hold for
  the delays of ADR 0013's note of 2026-12-08; they are measured again if those change.

## Note (2026-12-09)

The stops of about 10 s did end because the terrain map forgot cells: a forgotten
neighbor made a lethal cell's slope 22.6 degrees instead of 33.5, where the elevation
model has about 31. ADR 0016 keeps the cells, lowers the stand-in's center of mass to
0.22 m (it holds 40 degrees) and makes slopes lethal from 35 degrees. Tipping over
backwards (point 3 above) came from the same high center of mass.
