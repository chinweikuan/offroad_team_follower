import time
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor

import pytest

from offroad_worlds.stl import read_stl
from offroad_worlds.dem import DemTerrain
from offroad_worlds.terrain import Terrain, TerrainSpec
from offroad_worlds import world
from offroad_worlds.world import COMPLETE, write_world, write_world_once

SMALL = Terrain(TerrainSpec(length_x=20.0, length_y=10.0, cell=0.5))


def mesh_uris(sdf, element):
    link = ET.parse(sdf).getroot().find('world/model/link')
    return [e.findtext('geometry/mesh/uri').removeprefix('file://') for e in link.iter(element)]


def test_single_visual_mesh(tmp_path):
    files = write_world(SMALL, tmp_path, tile_size=None)
    assert mesh_uris(files.sdf, 'collision') == [str(tmp_path / 'collision.stl')]
    assert mesh_uris(files.sdf, 'visual') == [str(tmp_path / 'collision.stl')]


def test_tiled_visuals_cover_the_collision_mesh(tmp_path):
    files = write_world(SMALL, tmp_path, tile_size=5.0)
    visuals = mesh_uris(files.sdf, 'visual')
    assert len(visuals) == files.visuals == 2 * 4
    assert sum(len(read_stl(v)) for v in visuals) == files.collision_triangles
    assert files.visual_triangles == files.collision_triangles


def test_tile_size_must_be_a_multiple_of_cell(tmp_path):
    with pytest.raises(ValueError):
        write_world(SMALL, tmp_path, tile_size=1.2)


def test_real_time_factor(tmp_path):
    files = write_world(SMALL, tmp_path, tile_size=None, real_time_factor=0)
    assert ET.parse(files.sdf).getroot().findtext('world/physics/real_time_factor') == '0'


def test_real_terrain_world(tmp_path):
    files = write_world(DemTerrain(), tmp_path)
    assert files.visuals == 20 * 4               # 200 x 40 m in 10 m tiles
    assert files.collision_triangles == 2 * 640 * 128
    assert files.visual_triangles == files.collision_triangles


def test_write_once_in_parallel(tmp_path, monkeypatch):
    # Parallel episodes (ADR 0024): one writer, and the rest get the finished files.
    calls = []

    def slow_write(*args, **kwargs):
        calls.append(1)
        time.sleep(0.2)          # long enough for the others to arrive meanwhile
        return write_world(*args, **kwargs)

    monkeypatch.setattr(world, 'write_world', slow_write)
    out = tmp_path / 'w'
    with ThreadPoolExecutor(4) as pool:
        sdfs = list(pool.map(lambda _: write_world_once(SMALL, out, None, 3.0), range(4)))
    assert len(calls) == 1
    assert sdfs == [out / 'world.sdf'] * 4
    assert (out / COMPLETE).exists()
    assert ET.parse(sdfs[0]).getroot().findtext('world/physics/real_time_factor') == '3.0'
    mtime = sdfs[0].stat().st_mtime_ns
    write_world_once(SMALL, out, None, 3.0)
    assert len(calls) == 1 and sdfs[0].stat().st_mtime_ns == mtime


def test_write_once_finishes_an_unfinished_world(tmp_path):
    out = tmp_path / 'w'
    out.mkdir()
    (out / 'world.sdf').write_text('half written')    # no marker: an interrupted write
    sdf = write_world_once(SMALL, out, None)
    assert ET.parse(sdf).getroot().find('world') is not None
