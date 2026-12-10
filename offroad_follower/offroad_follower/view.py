"""What the rule program is given every step (ADR 0018). The teacher and the baseline
build it from different inputs; the program does not know which one it has.

| | Path | People | States |
|---|---|---|---|
| Teacher | The trail | Everyone, true positions and velocities | The script's |
| Baseline | Breadcrumbs | Those detected or remembered, differenced velocities | None |

Everything is in the odom frame (the world frame in simulation, ADR 0006).
"""

from dataclasses import dataclass

import numpy as np
from offroad_team.team import State

from offroad_follower.path import Path


@dataclass(frozen=True)
class PersonView:
    id: int
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    state: State | None = None  # the script's state: the teacher only

    @property
    def xy(self) -> np.ndarray:
        return np.array([self.x, self.y])

    @property
    def velocity(self) -> np.ndarray:
        return np.array([self.vx, self.vy])


@dataclass(frozen=True)
class View:
    time: float  # s
    robot: tuple[float, float, float]  # x, y, yaw
    path: Path
    leader: PersonView  # from the beacon
    members: tuple[PersonView, ...] = ()

    @property
    def people(self) -> tuple[PersonView, ...]:
        return (self.leader,) + self.members
