# Weasel Trail, section C

A 200 x 40 m strip of real terrain along Weasel Trail, Hubbard Brook Experimental Forest,
New Hampshire, USA. The trail crosses a steep sidehill here: the trail itself is gentle
(median grade 8 %), the slope around it is steep (median 18 degrees). See ADR 0004.

| File | Content |
|---|---|
| `heights.npy` | Heights, 41 x 201, 1 m grid, meters relative to the origin. Row 0 at y = +20 m, column 0 at x = -100 m |
| `trail.csv` | The trail line, x, y, z in meters, every 1 m |
| `meta.json` | Size, georeference (UTM origin, heading), sources |

Frame: x runs along the trail section, y to the left, z up. The origin is on the trail,
at the middle of the section, at elevation 613.2 m.

## Sources and licenses

- **Heights**: USGS 3D Elevation Program (3DEP), 1 m DEM, tile
  `USGS_1M_19_x28y488_NY_NH_Gaps_D24`, bare-earth lidar. Public domain.
  https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/1m/Projects/NY_NH_Gaps_D24/TIFF/USGS_1M_19_x28y488_NY_NH_Gaps_D24.tif
- **Trail line** (`trail.csv`): OpenStreetMap way 195664133 (Weasel Trail), meters
  3875-4072 along the way, retrieved 2026-12-04 through the Overpass API.
  (c) OpenStreetMap contributors. Available under the Open Database License (ODbL) 1.0:
  https://www.openstreetmap.org/copyright. `trail.csv` is a derived database and is
  licensed under the ODbL, not under this repository's MIT license.

The OpenStreetMap line has few vertices, so it is only approximate; the real tread may
be a few meters away.

## Regenerate

```bash
pip install -r tools/terrain_extract/requirements.txt
curl -O <tile URL above>
# Overpass query for the trail, saved as weasel_trail.json:
#   [out:json];way(195664133);out geom tags;
python tools/terrain_extract/extract_strip.py \
    --dem USGS_1M_19_x28y488_NY_NH_Gaps_D24.tif --osm weasel_trail.json \
    --way 195664133 --from-m 3875 --to-m 4072 \
    --out offroad_worlds/offroad_worlds/data/weasel_trail_c
```
