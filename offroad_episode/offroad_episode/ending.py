"""When an episode ends (ADR 0013), without ROS.

Times count from the episode's start, so the warm-up is the first WARMUP seconds.

    time        LENGTH s after the warm-up                              normal
    route       the leader has stopped at the end of the route           normal
    tipped      the robot tilts more than TIP_ANGLE                      failure
    stuck       the stuck metric's situation (the leader in same-direction travel, more
                than STUCK_LEADER_DISTANCE m ahead along the trail) holds for STUCK_TIME s,
                and the robot stays within STUCK_MOVE m all along         failure
    left map    the robot's center is within EDGE_MARGIN of the terrain's edge failure

Coming close to people ends nothing; the metrics count it.
"""

import math
from collections import deque
from dataclasses import dataclass
from enum import IntEnum

from offroad_team.team import WARMUP

LENGTH = 240.0  # s after the warm-up
TIP_ANGLE = math.radians(60.0)
STUCK_LEADER_DISTANCE = 20.0  # m
STUCK_TIME = 30.0  # s
STUCK_MOVE = 0.5  # m
# The terrain ends at its edge. The robot's wheels reach 0.44 m from its center, and it
# brakes from 0.6 m/s in 0.18 m (ADR 0015): within 1 m it has left the map before it can
# drive off the edge and tip over, as a robot driving straight did (ADR 0017).
EDGE_MARGIN = 1.0  # m


class End(IntEnum):
    """Why an episode ended. The values match offroad_msgs/EpisodeStatus."""

    NONE = 0
    TIME = 1
    ROUTE = 2
    TIPPED = 3
    STUCK = 4
    LEFT_MAP = 5


FAILURES = (End.TIPPED, End.STUCK, End.LEFT_MAP)


@dataclass(frozen=True)
class Sample:
    time: float  # s since the episode started
    robot_x: float
    robot_y: float
    tilt: float  # rad between the robot's up axis and the vertical
    leader_ahead: float  # m along the trail from the robot to the leader (ADR 0017)
    leader_walking: bool  # same-direction travel: walking, not stopped or walking back
    leader_at_route_end: bool  # stopped at the end of the route


class Ending:
    def __init__(self, half_length: float, half_width: float):
        """The terrain spans x in [-half_length, half_length], y in [-half_width, ...]."""
        self.half_length = half_length
        self.half_width = half_width
        self._still = deque()  # (time, x, y) while the stuck situation holds

    def update(self, s: Sample) -> tuple[End, str]:
        """The reason to end now, with a sentence; End.NONE to go on."""
        if s.tilt > TIP_ANGLE:
            return End.TIPPED, f'the robot tilted {math.degrees(s.tilt):.0f} degrees'
        if (abs(s.robot_x) > self.half_length - EDGE_MARGIN
                or abs(s.robot_y) > self.half_width - EDGE_MARGIN):
            return End.LEFT_MAP, f'the robot left the map at ({s.robot_x:.1f}, {s.robot_y:.1f})'
        if s.time >= WARMUP + LENGTH:
            return End.TIME, f'{LENGTH:.0f} s after the warm-up'
        if s.leader_at_route_end:
            return End.ROUTE, 'the leader stopped at the end of the route'
        if self._stuck(s):
            return End.STUCK, (f'the robot moved less than {STUCK_MOVE} m in {STUCK_TIME:.0f} s '
                               'while the leader walked on')
        return End.NONE, ''

    def _stuck(self, s: Sample) -> bool:
        if not (s.time >= WARMUP and s.leader_walking
                and s.leader_ahead > STUCK_LEADER_DISTANCE):
            self._still.clear()
            return False
        self._still.append((s.time, s.robot_x, s.robot_y))
        # Keep the samples of the last STUCK_TIME s, plus the one just before them.
        while len(self._still) > 1 and self._still[1][0] <= s.time - STUCK_TIME:
            self._still.popleft()
        t0, x0, y0 = self._still[0]
        if s.time - t0 < STUCK_TIME:
            return False
        return all(math.hypot(x - x0, y - y0) < STUCK_MOVE for _, x, y in self._still)
