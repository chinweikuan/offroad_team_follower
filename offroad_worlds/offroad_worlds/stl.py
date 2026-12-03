"""Write a vertex grid as a binary STL triangle mesh."""

from pathlib import Path

import numpy as np


def triangles(vertices: np.ndarray) -> np.ndarray:
    """Two triangles per grid cell, shape (n, 3, 3), counter-clockwise seen from +z."""
    a, b = vertices[:-1, :-1], vertices[:-1, 1:]
    c, d = vertices[1:, :-1], vertices[1:, 1:]
    return np.concatenate([
        np.stack([a, c, b], axis=-2).reshape(-1, 3, 3),
        np.stack([b, c, d], axis=-2).reshape(-1, 3, 3),
    ])


def write_stl(vertices: np.ndarray, path: Path, header: bytes = b'offroad terrain') -> int:
    """Write the grid as binary STL and return the number of triangles."""
    tris = triangles(vertices)
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    record = np.zeros(len(tris), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')])
    record['n'] = normals
    record['v'] = tris
    with open(path, 'wb') as handle:
        handle.write(header.ljust(80, b' ')[:80])
        handle.write(np.uint32(len(tris)).tobytes())
        handle.write(record.tobytes())
    return len(tris)


def read_stl(path: Path) -> np.ndarray:
    """Triangles of a binary STL file, shape (n, 3, 3)."""
    data = Path(path).read_bytes()
    count = int(np.frombuffer(data, dtype='<u4', count=1, offset=80)[0])
    record = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')])
    return np.frombuffer(data, dtype=record, count=count, offset=84)['v']
