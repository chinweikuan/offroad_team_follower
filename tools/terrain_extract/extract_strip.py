"""Cut a strip of real terrain along a trail out of a USGS 3DEP 1 m DEM tile.

The strip is aligned with the trail: its x axis runs along the trail section, y to the
left, z up. It is resampled at 1 m and written with the trail line and its sources to a
data folder that offroad_worlds reads. Run it only to add or change a terrain; the
output is committed, so building and CI do not need the tile or the network.

Needs tifffile, imagecodecs and pyproj (requirements.txt), on the host:

    python tools/terrain_extract/extract_strip.py \\
        --dem USGS_1M_19_x28y488_NY_NH_Gaps_D24.tif --osm weasel_trail.json \\
        --way 195664133 --from-m 3875 --to-m 4072 \\
        --out offroad_worlds/offroad_worlds/data/weasel_trail_c

--osm is an Overpass API response (JSON, "out geom") that contains the trail way.
--from-m and --to-m select the trail section by distance along the way, in meters.
"""

import argparse
import json
from datetime import date
from pathlib import Path

import numpy as np
import tifffile
from pyproj import Transformer

LENGTH, WIDTH = 200.0, 40.0   # strip size, m
MAX_TRAIL_OFFSET = 18.0       # the trail may be at most this far from the center line, m
UTM_EPSG = 26919              # NAD83 / UTM zone 19N, the CRS of the 3DEP tile used here


def read_dem(path):
    """Heights and a function mapping (easting, northing) to fractional pixel indices."""
    with tifffile.TiffFile(path) as tif:
        geo = tif.geotiff_metadata
        if geo.get('ProjectedCSTypeGeoKey') != UTM_EPSG:
            raise SystemExit(f'expected EPSG:{UTM_EPSG}, got {geo.get("ProjectedCSTypeGeoKey")}')
        z = tif.pages[0].asarray().astype(np.float64)
    z[z < -1000] = np.nan  # no-data value
    sx, sy = geo['ModelPixelScale'][:2]
    x0, y0 = geo['ModelTiepoint'][3:5]
    # PixelIsArea (raster type 1): the tie point is a pixel's corner, so centers sit half a
    # pixel in.
    offset = 0.5 if geo.get('GTRasterTypeGeoKey', 1) == 1 else 0.0

    def to_pixel(e, n):
        return (np.asarray(e) - x0) / sx - offset, (y0 - np.asarray(n)) / sy - offset

    return z, to_pixel


def bilinear(z, col, row):
    c0, r0 = np.floor(col).astype(int), np.floor(row).astype(int)
    inside = (c0 >= 0) & (r0 >= 0) & (c0 < z.shape[1] - 1) & (r0 < z.shape[0] - 1)
    if not inside.all():
        raise SystemExit('the strip reaches outside the DEM tile')
    fc, fr = col - c0, row - r0
    return (z[r0, c0] * (1 - fc) * (1 - fr) + z[r0, c0 + 1] * fc * (1 - fr)
            + z[r0 + 1, c0] * (1 - fc) * fr + z[r0 + 1, c0 + 1] * fc * fr)


def trail_section(osm_path, way_id, start_m, end_m):
    """The way resampled every 1 m between start_m and end_m, in UTM (easting, northing)."""
    ways = [w for w in json.loads(Path(osm_path).read_text())['elements'] if w.get('id') == way_id]
    if not ways:
        raise SystemExit(f'way {way_id} not in {osm_path}')
    way = ways[0]
    to_utm = Transformer.from_crs(4326, UTM_EPSG, always_xy=True)
    e, n = to_utm.transform([p['lon'] for p in way['geometry']], [p['lat'] for p in way['geometry']])
    points = np.stack([e, n], axis=1)
    along = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))])
    s = np.arange(start_m, min(end_m, along[-1]) + 1e-9, 1.0)
    section = np.stack([np.interp(s, along, points[:, 0]), np.interp(s, along, points[:, 1])], 1)
    return way, section


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--dem', type=Path, required=True)
    parser.add_argument('--osm', type=Path, required=True)
    parser.add_argument('--way', type=int, required=True)
    parser.add_argument('--from-m', type=float, required=True)
    parser.add_argument('--to-m', type=float, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()

    z, to_pixel = read_dem(args.dem)
    way, trail = trail_section(args.osm, args.way, args.from_m, args.to_m)

    # Frame: origin at the trail's middle point, x along the section's chord, y to the left.
    origin = trail[len(trail) // 2]
    x_axis = (trail[-1] - trail[0]) / np.linalg.norm(trail[-1] - trail[0])
    y_axis = np.array([-x_axis[1], x_axis[0]])
    local = (trail - origin) @ np.stack([x_axis, y_axis], axis=1)
    if np.abs(local[:, 1]).max() > MAX_TRAIL_OFFSET:
        raise SystemExit(f'the trail leaves the strip: {np.abs(local[:, 1]).max():.1f} m off center')
    keep = np.abs(local[:, 0]) <= LENGTH / 2
    local = local[keep]

    # Heights on a 1 m grid. Row 0 is at +y and column 0 at -x, as in Terrain.vertices().
    xs = np.arange(-LENGTH / 2, LENGTH / 2 + 1)
    ys = np.arange(WIDTH / 2, -WIDTH / 2 - 1, -1)
    gx, gy = np.meshgrid(xs, ys)
    world = origin + gx[..., None] * x_axis + gy[..., None] * y_axis
    heights = bilinear(z, *to_pixel(world[..., 0], world[..., 1]))
    if np.isnan(heights).any():
        raise SystemExit('the strip covers no-data cells')
    elevation_origin = float(bilinear(z, *to_pixel(*origin)))
    heights -= elevation_origin

    # Trail heights from the resampled strip, so the line lies on the simulated surface.
    # (Sampling the original DEM instead differs by up to about 8 cm after rotation.)
    trail_z = bilinear(heights, local[:, 0] + LENGTH / 2, WIDTH / 2 - local[:, 1])

    args.out.mkdir(parents=True, exist_ok=True)
    np.save(args.out / 'heights.npy', heights.astype(np.float32))
    np.savetxt(args.out / 'trail.csv', np.column_stack([local, trail_z]), fmt='%.3f',
               delimiter=',', header='x,y,z', comments='')
    meta = {
        'length_x': LENGTH, 'length_y': WIDTH, 'cell': 1.0,
        'frame': 'x along the trail section, y to the left, z up; origin on the trail',
        'origin_utm': {'epsg': UTM_EPSG, 'easting': round(float(origin[0]), 2),
                       'northing': round(float(origin[1]), 2)},
        'x_axis_heading_deg_from_east': round(float(np.degrees(np.arctan2(x_axis[1], x_axis[0]))), 3),
        'elevation_at_origin_m': round(elevation_origin, 3),
        'dem': {'file': args.dem.name, 'source': 'USGS 3DEP 1 m DEM', 'license': 'public domain'},
        'trail': {'source': 'OpenStreetMap', 'way': args.way,
                  'name': way.get('tags', {}).get('name', ''),
                  'section_m': [args.from_m, args.to_m],
                  'license': 'ODbL 1.0, (c) OpenStreetMap contributors'},
        'extracted': date.today().isoformat(),
    }
    (args.out / 'meta.json').write_text(json.dumps(meta, indent=2) + '\n')
    print(f'{args.out}: heights {heights.shape}, relief {np.ptp(heights):.1f} m, '
          f'trail {len(local)} points within {np.abs(local[:, 1]).max():.1f} m of the center line')


if __name__ == '__main__':
    main()
