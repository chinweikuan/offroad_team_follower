"""The baseline's inputs (ADR 0011, ADR 0018), without ROS: what it knows of the leader
and the people, built into a View from what the robot senses.

- The leader: the beacon, its position exact (ADR 0009); the path is the breadcrumbs it
  leaves (path.py), and its mode is judged from its velocity (leader_mode.py).
- The people: the detector's output (ADR 0009), within 3 m all around and 3 to 20 m
  ahead, each with its ID; velocities are differences of positions (tracks.py).
- People out of sight are remembered (PeopleMemory) for MEMORY_TIME s, a memory of 0 s
  forgetting them at once. Most are hidden behind someone ahead in single file, or 3 m
  or more behind the robot. They are carried on at the team's pace: someone walking when
  last seen moves along the path as far as the leader's farthest point along it has
  moved since, and someone standing stays where they were. In a team that walks
  together that is where a member out of sight is; their own last velocity would carry
  someone who stopped behind the robot through it, and a fading one left those hidden
  ahead behind the member in front of them (phase 2.d). Only someone faster than the
  team is put behind where they are, until they come within 3 m of the robot and are
  seen. Velocities span a short gap out of sight (Tracks' keep), so that someone at the
  edge of the near zone does not start from zero every time they are seen again.
- Resting (RestJudge): the baseline cannot read the script's states. A member standing
  still, slower than REST_SPEED, for REST_TIME while the one they would follow walks
  away from them, faster than WALKING_SPEED along the path, is resting, and is until
  they walk again, faster than WALK_AGAIN: so that one still resting when the leader
  stops to wait for them (S6) still counts. The one they would follow is the nearest
  ahead along the path who is not resting, the leader, a member or the robot, as the
  script's members follow (offroad_team). Members queueing behind someone who stopped
  (S2, S7), waiting for a leader walking back toward them (S3) or behind a robot that
  stands are not resting; with the leader walking as the test, the last two were
  (phase 2.d).
"""

import math
from collections import deque

import numpy as np
from offroad_team.team import LEADER_ID, State

from offroad_follower.leader_mode import WALKING_SPEED
from offroad_follower.path import KEEP_BEHIND, Breadcrumbs
from offroad_follower.tracks import WINDOW, Tracks
from offroad_follower.view import PersonView, View

ROBOT = -1  # the robot's ID in Tracks
MEMORY_TIME = 30.0  # s an out-of-sight person is remembered
REST_SPEED = 0.1  # m/s
REST_TIME = 3.0  # s
WALK_AGAIN = 0.2  # m/s


class PeopleMemory:
    """The people last seen, and where they would be now."""

    def __init__(self, memory_time: float = MEMORY_TIME):
        self.memory_time = memory_time
        # id -> (time, x, y, vx, vy, s, d, walking, the leader's farthest s then)
        self._last: dict[int, tuple] = {}

    def update(self, time: float, seen: dict[int, tuple[float, float, float, float]],
               path: Breadcrumbs, farthest: float):
        """seen: id -> (x, y, vx, vy) of everyone seen at time; farthest: the leader's
        farthest s so far."""
        for pid, (x, y, vx, vy) in seen.items():
            s, d = path.project(x, y)
            walking = float(np.hypot(vx, vy)) > WALKING_SPEED
            self._last[pid] = (time, x, y, vx, vy, s, d, walking, farthest)
        for pid in [p for p, last in self._last.items() if time - last[0] > self.memory_time]:
            del self._last[pid]

    def people(self, time: float, path: Breadcrumbs, farthest: float, team_speed: float
               ) -> dict[int, tuple[float, float, float, float]]:
        """id -> (x, y, vx, vy) now: as seen, or carried on at the team's pace. Someone
        remembered behind the path's start, which is cut KEEP_BEHIND m behind the robot,
        is left out: placed on the path they would seem nearer than they are."""
        out = {}
        for pid, (t, x, y, vx, vy, s, d, walking, then) in self._last.items():
            if t >= time:
                out[pid] = (x, y, vx, vy)
                continue
            if time - t > self.memory_time:
                continue
            if walking:
                s += farthest - then
            if s < path.start:
                continue
            if walking:
                x, y = path.point(s, d)
                heading = float(path.heading(s))
                vx, vy = team_speed * math.cos(heading), team_speed * math.sin(heading)
            else:
                vx, vy = 0.0, 0.0
            out[pid] = (float(x), float(y), vx, vy)
        return out


class RestJudge:
    """Who is resting, from their speed and whether the one ahead walks away."""

    def __init__(self):
        self._still_since: dict[int, float] = {}
        self._resting: set[int] = set()

    def update(self, time: float, pid: int, speed: float, left_behind: bool) -> bool:
        """left_behind: the one they would follow walks away from them."""
        if pid in self._resting:
            if speed > WALK_AGAIN:
                self._resting.discard(pid)
            return pid in self._resting
        if speed < REST_SPEED and left_behind:
            since = self._still_since.setdefault(pid, time)
            if time - since >= REST_TIME:
                self._resting.add(pid)
                self._still_since.pop(pid, None)
        else:
            self._still_since.pop(pid, None)
        return pid in self._resting

    def resting(self, pid: int) -> bool:
        return pid in self._resting


def first_path(robot, leader_xy, detections) -> list:
    """The corners of the path before the leader has left any breadcrumbs. The team starts
    in single file on the trail with the robot in it (requirements, section 6): the line
    through everyone seen and the robot, in their order toward the leader, follows the
    trail's bends. A straight line to the leader was up to 1.2 m off the trail; the robot
    drove beside the people for 30 s, and turned at its end, where the leader's
    breadcrumbs begin (phase 2.d). Carried KEEP_BEHIND back past the last one, along the
    last piece, so that someone behind projects behind."""
    robot_xy = np.asarray(robot[:2], dtype=float)
    leader = np.asarray(leader_xy, dtype=float)
    ahead = leader - robot_xy
    length = max(float(np.hypot(*ahead)), 1e-6)
    unit = ahead / length
    along = {pid: float(np.dot(np.subtract(xy, robot_xy), unit))
             for pid, xy in detections.items()}
    people = [np.asarray(detections[pid], dtype=float)
              for pid in sorted(along, key=along.get) if along[pid] < length]
    order = sorted([robot_xy, *people], key=lambda xy: float(np.dot(xy - robot_xy, unit)))
    corners = [*order, leader]
    back = corners[0] - corners[1]
    back = corners[0] + KEEP_BEHIND * back / max(float(np.hypot(*back)), 1e-6)
    return [back, *corners]


class BaselineInputs:
    """Every step: the robot's pose, the beacon's leader and the detections, to a View."""

    def __init__(self, memory_time: float = MEMORY_TIME):
        self.path: Breadcrumbs | None = None
        self.tracks = Tracks(keep=memory_time)
        self.memory = PeopleMemory(memory_time)
        self.rest = RestJudge()
        self.farthest = -math.inf  # the leader's farthest s along the path
        self._farthest: deque = deque()  # (time, farthest) over the last WINDOW s

    def view(self, time: float, robot, leader_xy, detections: dict[int, tuple[float, float]]
             ) -> View:
        """robot: (x, y, yaw); leader_xy and detections (id -> (x, y)) in the same frame."""
        if self.path is None:
            self.path = Breadcrumbs(*first_path(robot, leader_xy, detections))
        else:
            self.path.add(*leader_xy)
        self.path.cut(self.path.project(robot[0], robot[1])[0])
        seen = {LEADER_ID: tuple(leader_xy), **{p: tuple(xy) for p, xy in detections.items()}}
        self.tracks.update(time, {**seen, ROBOT: tuple(robot[:2])})
        velocities = {p: self.tracks.velocity(p) for p in seen}
        self.farthest = max(self.farthest, self.path.project(*leader_xy)[0])
        self.memory.update(time, {p: (*seen[p], *velocities[p]) for p in seen}, self.path,
                           self.farthest)
        people = []
        remembered = self.memory.people(time, self.path, self.farthest,
                                        self._team_speed(time))
        along = self._along({**remembered, ROBOT: (*robot[:2], *self.tracks.velocity(ROBOT))})
        for pid, (x, y, vx, vy) in sorted(remembered.items()):
            if pid == LEADER_ID:
                continue
            if pid in seen:
                resting = self.rest.update(time, pid, float(np.hypot(vx, vy)),
                                           self._left_behind(pid, along))
            else:
                resting = self.rest.resting(pid)
            people.append(PersonView(pid, x, y, vx, vy, State.RESTING if resting else None))
        leader = PersonView(LEADER_ID, *leader_xy, *velocities[LEADER_ID], None)
        return View(time, tuple(robot), self.path, leader, tuple(people))

    def _along(self, everyone) -> dict[int, tuple[float, float]]:
        """id -> (s, speed along the path)."""
        out = {}
        for pid, (x, y, vx, vy) in everyone.items():
            s = self.path.project(x, y)[0]
            h = float(self.path.heading(s))
            out[pid] = (s, vx * math.cos(h) + vy * math.sin(h))
        return out

    def _left_behind(self, pid: int, along) -> bool:
        """The nearest ahead of pid who is not resting walks away from them."""
        s = along[pid][0]
        ahead = [(a[0], a[1]) for q, a in along.items()
                 if q != pid and a[0] > s and not self.rest.resting(q)]
        return bool(ahead) and min(ahead)[1] > WALKING_SPEED

    def _team_speed(self, time: float) -> float:
        """How fast the leader's farthest point moved over the last WINDOW s: their pace
        forward, zero while they stop or walk back. Their s counts past the path's last
        point (Breadcrumbs.project): the path's end alone moves a breadcrumb at a time,
        and the pace over WINDOW was off by up to 0.26 m/s (phase 2.d)."""
        self._farthest.append((time, self.farthest))
        while len(self._farthest) > 2 and self._farthest[1][0] <= time - WINDOW + 1e-9:
            self._farthest.popleft()
        (t0, f0), (t1, f1) = self._farthest[0], self._farthest[-1]
        return (f1 - f0) / (t1 - t0) if t1 > t0 else 0.0
