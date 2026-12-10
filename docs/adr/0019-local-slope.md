# 0019. Slope and step against the local slope

Status: Accepted
Date: 2026-12-10

## Context

The first episodes of the rule program with Nav2's Regulated Pure Pursuit (phase 2.c,
ADR 0018) ended stuck in 3 of 21, all at the same place: trail s of about 65 m, where the
trail crosses a 28 degree slope (24 to 28.6 degrees in the elevation model). The robot's
terrain map showed lethal cells on the trail a few meters ahead. RPP stops before a
lethal cell on its path and does not steer around it. Standing, the robot saw those cells
from the same place scan after scan, and they stayed.

The elevation model has nothing lethal there. What the map had:

- Every observed cell's height was within 0.1 m of the elevation model, with a median
  error of 6 mm, in 11 scans recorded at s = 60 to 66 m with the raw camera points.
  The heights were right.
- The step layer compares a cell with its 8 neighbors and the slope layer differences
  cells 1 or 2 apart (ADR 0015). On a 28 degree slope diagonal neighbors already differ by
  0.11 m, 0.04 m short of the lethal 0.15 m step; the slope over 0.3 m moves by about 7
  degrees per 0.04 m of error. Cells within 0.04 m of the truth made steps of 0.16 m and
  slopes of 35 to 42 degrees: 55 lethal cells within 5 m of the robot over the 11 scans.
- The error comes from each cell's height being the mean of the scan's points in it
  (ADR 0015): where a scan covers only part of a cell, the mean is off by up to half the
  cell's rise. Consecutive scans see the cell the same way, so the error stays: averaging
  the 11 scans did not reduce it, and a plane fitted to each cell's own 4 or 5 points was
  worse.

The lethal cells lay within about 1.5 m of people in most scans, which first suggested the
people's points. Clearing the ground around people (0.45 m) halved the cells and still
left 2 of 21 episodes stuck, and synthetic scans of a person on a slope made no step. The
people walk on the trail, where the steep stretch is.

## Options

### A. Raise the thresholds

A lethal step of 0.2 m and slope of 38 degrees would leave margin on 28 degrees. The
stand-in holds 40 degrees (ADR 0016) and 0.15 m is about its wheel radius; both would move
toward what the robot cannot do, everywhere, to cover noise on one stretch.

### B. Measure slope and step against the local slope

The slope is the least-squares plane of a 5 x 5 cell window (0.75 m). The step is what is
left of a height difference once the local rise is taken off: the rise along x and y is
the median of the window's adjacent differences. The plane averages 25 cells; a median
is not pulled by a ledge, which only a few of the adjacent differences cross, while a
plane fitted through a ledge takes part of it as slope.

### C. Fuse heights over scans

Standard in elevation mapping, but here the error repeats from scan to scan (above).

## Decision

B, with `slope_window_cells: 2`. On the 11 recorded maps: lethal cells 55 to 0, largest
slope 30 degrees, largest step 0.13 m. In synthetic tests with every cell offset by up to
4 cm on a 28 degree slope, no step reaches 0.1 m and no slope 31 degrees, where the old
computation made false steps or slopes; a 0.18 m ledge on the same slope is still a
step, and 30 and 40 degree slopes keep their angle within 0.5 degrees. The thresholds stay
(ADR 0015, ADR 0016).

## Consequences

- RPP, S1 to S7 with seeds 100001 to 100003: stuck 3 of 21 before, 0 after; safety filter
  terrain interventions 2 before, 1 after.
- Where a window has fewer than 6 observed cells, the slope falls back to the nearest
  neighbors; with fewer than 3 adjacent differences per axis, the step is the raw
  difference, as before.
- A ledge shorter than about 2 cells along the slope, such as a single rock on a steep
  slope, is measured against the slope around it, as it should be; a slope that bends
  sharply within 0.75 m is smoothed.
- ADR 0015's step "compares adjacent cells only" still holds; the comparison now takes
  the local slope off first.
