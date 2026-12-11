"""Velocities from positions over time: the difference of positions WINDOW s apart, as
the metrics compute them (offroad_metrics.social). For people whose true velocity is not
given: in phase 2.c everyone, later the baseline's detections (ADR 0018).
"""

from collections import deque

import numpy as np
from offroad_metrics.social import VELOCITY_WINDOW

WINDOW = VELOCITY_WINDOW  # s, as the metrics: what the rules avoid is what is measured


class Tracks:
    def __init__(self, window: float = WINDOW):
        self.window = window
        self._history: dict[int, deque] = {}

    def update(self, time: float, positions: dict[int, tuple[float, float]]) -> None:
        """Positions of everyone seen at time; anyone not among them is forgotten."""
        for pid in list(self._history):
            if pid not in positions:
                del self._history[pid]
        for pid, (x, y) in positions.items():
            history = self._history.setdefault(pid, deque())
            history.append((time, x, y))
            while len(history) > 2 and history[1][0] <= time - self.window + 1e-9:
                history.popleft()

    def velocity(self, pid: int) -> np.ndarray:
        """Over the last WINDOW s, or as long as they have been seen; zero at first."""
        history = self._history.get(pid)
        if not history or len(history) < 2:
            return np.zeros(2)
        t0, x0, y0 = history[0]
        t1, x1, y1 = history[-1]
        return np.zeros(2) if t1 <= t0 else np.array([x1 - x0, y1 - y0]) / (t1 - t0)
