"""The path the robot follows (ADR 0018).

The teacher follows the trail (offroad_team's Trail). The baseline knows no trail and
follows the leader's path instead: the leader's positions from the beacon, placed in the
odom frame with the robot's own motion, as breadcrumbs. Both give a place along the path
as s, the distance along it, and d, the offset to its left, so the rule program does not
know which one it has.

Breadcrumbs grow at the far end only, toward where the path has been heading over its
last CHORD m. A leader who walks back over the path, or beside it within REJOIN m, is
placed on it by projection and adds nothing: the path does not fold back on itself, and
the leader's s shrinks as they come back. REJOIN covers the
leader walking back 1 m to the side (the team script's PASS_OFFSET) of a path laid down
up to 0.5 m to the other side (its LATERAL_DRIFT). The path is cut KEEP_BEHIND m behind
the robot; s keeps counting from where it started, so it does not jump when it is cut.
"""

from typing import Protocol

import numpy as np

SPACING = 1.0  # m between breadcrumbs: the leader drifts sideways at up to 0.4 m/s,
#                and starting off, slower forward than that, 0.2 m apart they turned the
#                path 80 degrees at once; the robot stopped in the bend (phase 2.d)
REJOIN = 2.5  # m from the path: a leader this close is on it
CHORD = 3.0  # m: the path's heading at the far end is the chord over its last CHORD m
AHEAD = np.radians(45.0)  # a leader within this of that heading walks it on; drifting
#                           sideways at up to 0.4 m/s while walking 0.6 m/s turns 34
#                           degrees. Measured from the last segment alone, a leader
#                           turning back in three steps of 60 degrees each, stepping
#                           aside first, laid the path back over itself (phase 2.d)
KEEP_BEHIND = 10.0  # m of path kept behind the robot: team position looks 8 m back
#                     (rules.py), and someone farther behind than the path's start
#                     would project onto it, nearer than they are


class Path(Protocol):
    def point(self, s, d=0.0) -> np.ndarray: ...

    def heading(self, s) -> np.ndarray: ...

    def project(self, x: float, y: float) -> tuple[float, float]: ...


class Breadcrumbs:
    def __init__(self, *points):
        """The path starts as the line through points, the last the leader's position,
        with breadcrumbs SPACING apart or less along each piece."""
        corners = np.asarray(points, dtype=float)
        pieces = [corners[:1]]
        for a, b in zip(corners[:-1], corners[1:]):
            n = max(1, int(np.ceil(np.hypot(*(b - a)) / SPACING)))
            pieces.append(np.linspace(a, b, n + 1)[1:])
        self.xy = np.vstack(pieces)
        self.s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(self.xy, axis=0).T))])

    @classmethod
    def from_points(cls, xy) -> 'Breadcrumbs':
        """The path through breadcrumbs as they are, such as the observation's (n, 2),
        n >= 2: not resampled, so its points and lengths are exactly theirs."""
        path = cls.__new__(cls)
        path.xy = np.asarray(xy, dtype=float)
        path.s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(path.xy, axis=0).T))])
        return path

    @property
    def start(self) -> float:
        return float(self.s[0])

    @property
    def end(self) -> float:
        return float(self.s[-1])

    def add(self, x: float, y: float) -> float:
        """Places the leader at (x, y); returns their s. A leader ahead of the far end,
        within AHEAD of the path's heading over its last CHORD m, or farther than
        REJOIN from the path, extends it once SPACING from its last point."""
        s, d = self.project(x, y)
        heading = self.xy[-1] - self.point(self.end - CHORD)
        if not np.any(heading):
            heading = self.xy[-1] - self.xy[-2]
        out = np.array([x, y]) - self.xy[-1]
        beyond = (np.dot(out, heading)
                  > np.cos(AHEAD) * np.hypot(*out) * np.hypot(*heading))
        if not beyond and abs(d) <= REJOIN:
            return s
        step = np.hypot(x - self.xy[-1, 0], y - self.xy[-1, 1])
        if step < SPACING - 1e-6:
            return s
        self.xy = np.vstack([self.xy, [x, y]])
        self.s = np.append(self.s, self.end + step)
        return self.end

    def cut(self, robot_s: float) -> None:
        """Drops the path more than KEEP_BEHIND behind robot_s, keeping two points."""
        keep = max(0, min(int(np.searchsorted(self.s, robot_s - KEEP_BEHIND)) - 1,
                          len(self.s) - 2))
        self.xy, self.s = self.xy[keep:], self.s[keep:]

    def point(self, s, d=0.0) -> np.ndarray:
        """(x, y) at s along the path and d to its left; s is clamped to the path."""
        s = np.clip(np.asarray(s, dtype=float), self.start, self.end)
        x = np.interp(s, self.s, self.xy[:, 0])
        y = np.interp(s, self.s, self.xy[:, 1])
        tx, ty = self._direction(s)
        d = np.asarray(d, dtype=float)
        return np.stack([x - d * ty, y + d * tx], axis=-1)

    def heading(self, s) -> np.ndarray:
        tx, ty = self._direction(np.clip(np.asarray(s, dtype=float), self.start, self.end))
        return np.arctan2(ty, tx)

    def project(self, x: float, y: float) -> tuple[float, float]:
        """(s, d) of the nearest point on the path to (x, y). Past the far end, along the
        last segment's line: the leader is usually up to SPACING beyond it, and their s
        would otherwise move in steps of a breadcrumb, SPACING or more, as the path grows,
        the gap to them and the speed following it with them (phase 2.d)."""
        a = self.xy[:-1]
        ab = np.diff(self.xy, axis=0)
        p = np.array([x, y], dtype=float)
        t = np.clip(np.einsum('ij,ij->i', p - a, ab)
                    / np.maximum(np.einsum('ij,ij->i', ab, ab), 1e-12), 0.0, 1.0)
        t[-1] = max(t[-1], float(np.dot(p - a[-1], ab[-1])
                                 / max(float(np.dot(ab[-1], ab[-1])), 1e-12)))
        nearest = a + t[:, None] * ab
        k = int(np.argmin(np.hypot(*(p - nearest).T)))
        s = float(self.s[k] + t[k] * (self.s[k + 1] - self.s[k]))
        tx, ty = ab[k] / max(np.hypot(*ab[k]), 1e-12)
        offset = p - nearest[k]
        return s, float(-ty * offset[0] + tx * offset[1])

    def _direction(self, s):
        """The direction of the segment that holds s."""
        k = np.clip(np.searchsorted(self.s, s, side='right') - 1, 0, len(self.s) - 2)
        ab = self.xy[k + 1] - self.xy[k]
        n = np.maximum(np.hypot(ab[..., 0], ab[..., 1]), 1e-12)
        return ab[..., 0] / n, ab[..., 1] / n
