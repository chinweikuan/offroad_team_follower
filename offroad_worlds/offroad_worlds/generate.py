"""Command line: generate a world.

    ros2 run offroad_worlds generate_world --out /tmp/offroad_world
    ros2 run offroad_worlds generate_world --out /tmp/synthetic --terrain synthetic --seed 3
"""

import argparse
from pathlib import Path

from offroad_worlds.dem import DEFAULT, DemTerrain
from offroad_worlds.terrain import Terrain, TerrainSpec
from offroad_worlds.world import write_world


def make_terrain(name: str, cell: float, seed: int):
    """'synthetic' for the generated terrain, otherwise a DEM folder under data/."""
    if name == 'synthetic':
        return Terrain(TerrainSpec(cell=cell, seed=seed))
    return DemTerrain(name, cell=cell)


def main():
    defaults = TerrainSpec()
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--out', type=Path, required=True, help='output directory')
    parser.add_argument('--terrain', default=DEFAULT,
                        help=f'DEM name under data/ (default {DEFAULT}), or synthetic')
    parser.add_argument('--seed', type=int, default=defaults.seed, help='synthetic terrain only')
    parser.add_argument('--cell', type=float, default=defaults.cell, help='mesh spacing, m')
    parser.add_argument('--tile-size', type=float, default=10.0,
                        help='visual tile side, m; 0 for a single visual mesh')
    parser.add_argument('--real-time-factor', type=float, default=1.0,
                        help='1 caps at real time, 0 runs as fast as possible')
    args = parser.parse_args()

    terrain = make_terrain(args.terrain, args.cell, args.seed)
    files = write_world(terrain, args.out, args.tile_size or None, args.real_time_factor)
    print(f'{files.sdf}: {files.collision_triangles} collision triangles, '
          f'{files.visuals} visual mesh(es) with {files.visual_triangles} triangles')


if __name__ == '__main__':
    main()
