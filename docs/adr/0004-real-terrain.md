# 0004. Real terrain: Weasel Trail, Hubbard Brook

Status: Accepted
Date: 2026-12-04

## Context

The synthetic terrain (ADR 0002) only has hills about 8 m across. Over 5 m it is much
gentler than real forested mountain terrain (median slope 5.6 against 15.7 degrees), and
it has no large hillside and no trail. The team needs a trail to walk on, and the robot
should meet terrain it cannot cross where real terrain would put it, so that avoiding it
is the job of the robot's planning, not of a simplified map.

Real elevation data is available: the USGS 3D Elevation Program (3DEP) publishes 1 m
bare-earth lidar DEMs of most of the United States, and all 3DEP products are public
domain. OpenStreetMap has trail lines (ODbL, attribution required).

Hubbard Brook Experimental Forest, New Hampshire, has 1 m lidar, a published field study
of its slopes (Gillin et al. 2015, see ADR 0002), and several trails. Along Weasel Trail
(4.7 km, 486-782 m elevation) 120 positions fit a 200 x 40 m strip that contains the
trail. Four strips with different character were compared:

| Strip | Relief | Terrain slope, median / p90 | Trail grade, median / max | Character |
|---|---|---|---|---|
| A | 21 m | 9 / 18 deg | 9 / 27 % | flat, then downhill |
| B | 12 m | 5 / 11 deg | 4 / 22 % | gentlest, on the ridge |
| C | 22 m | 18 / 27 deg | 8 / 21 % | gentle trail across a steep sidehill |
| D | 50 m | 16 / 21 deg | 25 / 33 % | steady steep descent |

## Options

### Keep the synthetic terrain, calibrated to real slope statistics

Unlimited maps from seeds. But matching real terrain needs a multi-scale spectrum, and
the result is still a model of terrain, chosen by us.

### Real terrain from a DEM

Real shape at every scale above 1 m, with a real trail, from a citable source. Detail
below 1 m is missing, and each new map has to be extracted.

## Decision

Use real terrain: strip C of Weasel Trail. The terrain should follow real conditions,
not values we choose ourselves, and the synthetic terrain did not look like real terrain.
Strip C is a typical mountain trail: the trail is gentle (median grade 8 %) while the
sidehill around it is steep (median 18 degrees). The team walks the trail; a robot that
leaves it meets steep ground and has to decide whether to cross or go around.

The trail line comes from OpenStreetMap as it is. It has few vertices, so it is only
approximate. If that matters later, the line can be corrected against the lidar.

## Consequences

- `tools/terrain_extract/extract_strip.py` cuts the strip out of the DEM tile along the
  trail and resamples it at 1 m; the result is committed under
  `offroad_worlds/offroad_worlds/data/weasel_trail_c/` with its sources and licenses.
  The trail line there is under the ODbL, not under this repository's MIT license.
- The default world uses this terrain. The synthetic terrain stays for tests and for
  experiments that need many maps.
- About 4 % of strip C is steeper than 30 degrees, where the stand-in starts to slide
  (ADR 0003). Go2 is rated for 40 degrees.
- The robot has to start parallel to the ground. Dropped level onto the 13.6 degree slope
  at the spawn point, it landed on one wheel, kept rotating after the others touched down
  and tipped over within 2 s. Raising it so that no wheel started inside the ground
  (0.1 and 4.9 cm clearance) did not help, so the cause was the uneven landing, not the
  wheel that started 1 mm inside the ground. Started flat on the ground, it stays put.
  `spawn_pose.py` computes this pose, and `test_world_launch.py` checks it.
- For unseen-terrain tests (scenario S8), other strips along the same or other trails can
  be extracted the same way.
