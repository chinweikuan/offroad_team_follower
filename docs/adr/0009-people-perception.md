# 0009. People perception: a geometric detector with a noise model

Status: Accepted
Date: 2026-12-05

## Context

The robot knows the leader through a beacon, assumed perfect (requirements, section 3).
It knows the other team members only through its own perception, and the privileged
teacher sees all of them. So perception sets how much the student and the baseline know,
and the gap to the teacher.

The robot model carries a depth camera for the terrain map, an RGB-D camera (60 degrees)
and a 360 degree lidar. Rendering them is most of the simulation's cost
(`docs/verification/large_map_rtf.md`): 1.73 times real time with all sensors, 4.69
without the lidar. The evaluation is about 320 runs of 4 minutes, 21 simulated hours.

What the target robot has. The Unitree Go2 carries a 4D LiDAR L1 (360 x 90 degrees,
20 m at 90 % reflectivity, 21,600 points per second, 11 Hz scans, +-2 cm) and a front RGB
camera (1280 x 720, 120 degrees, no depth); a RealSense D435i is optional. Its own
follow mode (ISS 2.0) does not use vision: it locates the handler by radio, as our
beacon does.

The L1 cannot find people far away. A scan has about 2,000 points (21,600 / 11) over the
hemisphere. A person 0.5 m wide and 1.7 m tall gets about 40 points at 2 m, 18 at 3 m,
7 at 5 m and less than 1 at 15 m. People at the following distance (10 to 20 m) are
found with the camera, and the lidar's part is the robot's surroundings.

Robots that work near people usually see all around them at short range: with a lidar
(Go2, ANYmal) or a ring of stereo cameras (Spot, Go1).

## Options

### A. An ideal detector

Take the true positions from the simulator and keep only the people a sensor could see:
inside the field of view and range, and not hidden by terrain or by another person. It
keeps the effects that mattered most in ros2_offroad_follower, where detection rates
varied from 38 to 80 % because of the field of view and occlusion. It has no position
error, missed detections or false detections.

### B. A real detector

Run a detector such as YOLO on rendered RGB images and take distances from depth. In
principle the most realistic, but the people are cylinders (walking figures are out of
scope), a detector working on rendered images says little about one working in a real
forest, and RGB rendering is the cost this decision tries to cut.

### C. An ideal detector with a noise model

A, plus position error that grows with distance, missed detections at a fixed rate and a
delay. All three can be set to 0.

## Decision

C, with all noise set to 0 for the main experiments, which makes it A. The comparison is
between decision and motion methods that share the detector, so the detector's errors
affect all of them alike; whether the ranking holds under realistic noise is an external
validity question, answered by turning the noise on later.

The detector computes, for each team member, every step:

| Zone | Range | Field of view | Stands for |
|---|---|---|---|
| Near | 0 to 3 m | 360 degrees | Lidar clustering |
| Far | 3 to 20 m | 120 degrees, ahead | Front camera with a person detector |

A member is detected when it is in a zone and at least one of three points on it (feet,
waist, head) has a clear line of sight from the sensor: not blocked by the terrain
(checked along the line on the elevation map) and not covered by a nearer person (their
angular extents overlap). It reports the member's position relative to the robot, with a
fixed ID per member.

- 120 degrees: the Go2's front camera. 60 degrees, the earlier value, was a rough
  version of a D435's RGB field (69 degrees) with no stronger reason.
- 20 m: the far end of the following distance (10 to 20 m). A person 20 m away is about
  15 x 52 pixels in a 1280-pixel, 120-degree image, near the limit of common detectors.
- 3 m: the L1 still puts about 18 points on a person there.

## Consequences

- Only the terrain camera is rendered. The RGB-D camera and the lidar stay in the robot
  model but are off by default. The simulation speed without both is to be measured; with
  only the lidar removed it was 4.69 times real time, which brings the 21 simulated
  hours of evaluation from about 12 to under 5 hours.
- The teacher reads the true positions directly, and the baseline and the student read
  the detector (ADR 0011).
- The noise parameters, for a later robustness run: far zone, range error growing with
  distance (a single camera estimates range from apparent size, about 10 to 15 % at
  20 m) and a smaller bearing error; near zone, a few centimeters; a miss rate; a delay.
  Their values should come from published detector results.
- Limits to report:
  - The detector is ideal. Real detectors miss people, see people that are not there,
    and are slower and less accurate at range.
  - Tracking is perfect: a member keeps its ID even after being out of sight. Real
    trackers switch IDs, especially after occlusion.
  - Near-zone detections stand for lidar clusters, which do not say who a person is. We
    assume the tracker carries the ID over from the camera.
  - The robot sees the terrain only in front (ADR 0007), while a Go2's lidar sees it all
    around.
  - The world has no trees, so vegetation never hides anyone.
- People also appear in the terrain map's obstacle layer, as obstacles without identity,
  so the costmap and the safety filter avoid them only when the terrain camera has seen
  them. Members beside the robot are known only to the detector, and whether the safety
  filter should read the near zone is decided with the filter in phase 1.

## Implementation note (2026-12-05)

`offroad_perception` checks people hiding people per line of sight instead of by angular
extent: a line from the sensor to a point on the target is blocked when it passes
through a nearer person's cylinder, within that person's height. This also covers
heights, which angular extents ignore: someone standing lower in a dip hides the feet and
waist of a person behind them but not the head. The decision is unchanged.
