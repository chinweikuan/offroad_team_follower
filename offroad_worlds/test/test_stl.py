import numpy as np

from offroad_worlds.stl import read_stl, triangles, write_stl
from offroad_worlds.terrain import Terrain, TerrainSpec


def test_round_trip(tmp_path):
    vertices = Terrain(TerrainSpec(length_x=4.0, length_y=2.0, cell=0.5)).vertices()
    count = write_stl(vertices, tmp_path / 'mesh.stl')
    assert count == 2 * 4 * 8
    assert np.array_equal(read_stl(tmp_path / 'mesh.stl'), triangles(vertices))


def test_triangles_face_up():
    tris = triangles(Terrain(TerrainSpec(length_x=4.0, length_y=2.0, cell=0.5)).vertices())
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    assert (normals[:, 2] > 0).all()
