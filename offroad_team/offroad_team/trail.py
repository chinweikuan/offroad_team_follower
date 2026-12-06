"""The trail as a smooth curve: positions by distance along it, and back (ADR 0012).

A person is placed by s, the distance along the trail, and d, the offset to the left of
it. The trail line from OpenStreetMap is a polyline with points 1 m apart and sharp
bends at some of them (up to 20 degrees on Weasel Trail). Offsets taken along a
polyline's normal jump at each bend, so the line is first smoothed with a moving average
over a few meters. That moves it less than 0.5 m, at the sharpest bends; less than the
width of the trail.
"""

import numpy as np

SMOOTH = 3.0  # m on each side of a point


class Trail:
    def __init__(self, points, smooth: float = SMOOTH):
        """points: (N, 2) or more columns, x and y first, along the trail in order."""
        xy = np.asarray(points, dtype=np.float64)[:, :2]
        if len(xy) < 2:
            raise ValueError('a trail needs at least two points')
        xy = _smooth(xy, smooth)
        steps = np.hypot(*np.diff(xy, axis=0).T)
        keep = np.concatenate([[True], steps > 1e-9])
        self.xy = xy[keep]
        self.s = np.concatenate([[0.0], np.cumsum(steps[steps > 1e-9])])
        self.length = float(self.s[-1])
        tangent = np.gradient(self.xy, self.s, axis=0)
        self._tangent = tangent / np.linalg.norm(tangent, axis=1, keepdims=True)

    def point(self, s, d=0.0) -> np.ndarray:
        """World (x, y) at distance s along the trail and d to its left; s is clamped."""
        s = np.clip(np.asarray(s, dtype=np.float64), 0.0, self.length)
        d = np.asarray(d, dtype=np.float64)
        x = np.interp(s, self.s, self.xy[:, 0])
        y = np.interp(s, self.s, self.xy[:, 1])
        tx, ty = self._direction(s)
        return np.stack([x - d * ty, y + d * tx], axis=-1)

    def heading(self, s) -> np.ndarray:
        """Direction of travel at s, rad."""
        tx, ty = self._direction(np.clip(np.asarray(s, dtype=np.float64), 0.0, self.length))
        return np.arctan2(ty, tx)

    def project(self, x: float, y: float) -> tuple[float, float]:
        """(s, d) of the nearest point on the trail to (x, y)."""
        a = self.xy[:-1]
        ab = np.diff(self.xy, axis=0)
        p = np.array([x, y], dtype=np.float64)
        t = np.clip(np.einsum('ij,ij->i', p - a, ab) / np.einsum('ij,ij->i', ab, ab), 0, 1)
        nearest = a + t[:, None] * ab
        k = int(np.argmin(np.hypot(*(p - nearest).T)))
        s = float(self.s[k] + t[k] * (self.s[k + 1] - self.s[k]))
        tx, ty = self._direction(s)
        offset = p - nearest[k]
        return s, float(-ty * offset[0] + tx * offset[1])

    def _direction(self, s):
        tx = np.interp(s, self.s, self._tangent[:, 0])
        ty = np.interp(s, self.s, self._tangent[:, 1])
        n = np.hypot(tx, ty)
        return tx / n, ty / n


def _smooth(xy: np.ndarray, half_width: float) -> np.ndarray:
    """Moving average over half_width m of arc on each side; the ends stay put."""
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])
    out = xy.copy()
    for i in range(1, len(xy) - 1):
        # Shrink the window near the ends so that it stays symmetric.
        w = min(half_width, s[i], s[-1] - s[i])
        near = np.abs(s - s[i]) <= w
        out[i] = xy[near].mean(axis=0)
    return out
