import xml.etree.ElementTree as ET

import pytest

from offroad_worlds.stl import read_stl
from offroad_worlds.dem import DemTerrain
from offroad_worlds.terrain import Terrain, TerrainSpec
from offroad_worlds.world import write_world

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
