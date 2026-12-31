"""The network's input, built from recorded observations (ADR 0022), with numpy only.

The same functions serve training, from a recording, and the policy node, from the
observations it has received, so that the two cannot differ. They need neither ROS nor
the other packages, so training runs on the Mac as it is.

From each row of observations (offroad_observation's vector, version 2, and the leader's
path) come two parts:

    grid     (2, 16, 16)  terrain cost (0 to 1, lethal 1) and the fraction seen, for the CNN
    vector   (D,)         the rest, for the MLP:
               self       4   linear and angular velocity, roll, pitch: the present only,
                              so that cloning does not learn to repeat its last command
                              (the copycat problem, ADR 0022)
               frames     FRAME per frame: the leader (x, y) and each member's slot
                              (detected, near, far, x, y), the present first, then every
                              `stride` rows back; each as it was seen, relative to the
                              robot at that time, or with `ego_frames` moved into the
                              robot's frame of the present row (below)
               path       2 per point: the leader's path relative to the robot, at
                              `path_offsets` m along it from the robot's projection on it,
                              held at the path's ends beyond them

Frames are taken by row, not by time: rows are 0.1 s apart and 20 of them span 1.96 to
2.08 s in 98% of the pilot's rows (2026-12-14); dataset.py drops the rows whose span is
off by more than 10%. Before `stride * (frames - 1)` rows exist, the oldest row stands in.
Values keep their units (m, m/s, rad); normalizing is left to training.

With `ego_frames` (ADR 0028), each past frame's leader and detected members are moved
into the present row's robot frame by the robot's pose (x, y, yaw in odom) at both rows:
a person standing still has the same (x, y) in every frame however the robot moves, so
the frames show people's own motion and not the robot's. A member slot not detected
keeps its (x, y) of 0. Seen as they were, the frames of a stopped leader were the same
only while the robot stood exactly still (ADR 0028). The poses are the recorder's
`robot_pose`, the latest /odom at each observation, as the node's are.
"""

from dataclasses import asdict, dataclass
import itertools

import numpy as np

# offroad_observation's vector (vector.py), version 2; test_features checks it there.
VERSION = 2
SIZE = 16                       # terrain grid cells per side
SELF, LEADER, MEMBER = 4, 2, 5
MEMBERS = 3
# The input vector starts with the robot's own state; these are its velocities, linear and
# angular, the numbers a network can copy instead of driving (model.py, ADR 0022).
VELOCITY = slice(0, 2)


def frame_size(members: int = MEMBERS) -> int:
    return LEADER + MEMBER * members


def observation_length(members: int = MEMBERS) -> int:
    return SELF + frame_size(members) + 2 * SIZE * SIZE


@dataclass(frozen=True)
class FeatureConfig:
    """Saved with the model: the policy node must build its input the same way."""
    frames: int = 5             # frames of the leader and members, the present included
    stride: int = 5             # rows between frames: 0.5 s, so 5 frames span 2 s
    path_behind: float = 5.0    # m of the leader's path behind the robot
    path_ahead: float = 25.0    # m ahead
    path_spacing: float = 1.0   # m between points: -5 to 25 m, 31 points
    ego_frames: bool = False    # past frames in the present robot frame (ADR 0028)

    def path_offsets(self) -> np.ndarray:
        n = int(round((self.path_behind + self.path_ahead) / self.path_spacing))
        return -self.path_behind + self.path_spacing * np.arange(n + 1)

    def history(self) -> int:
        """Rows needed for a full set of frames, the present included."""
        return self.stride * (self.frames - 1) + 1

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, values: dict) -> 'FeatureConfig':
        return cls(**values)


def vector_size(config: FeatureConfig, members: int = MEMBERS) -> int:
    """D: 4 + 5 x 17 + 31 x 2 = 151 with the defaults and three members."""
    return SELF + config.frames * frame_size(members) + 2 * len(config.path_offsets())


def member_orders(config: FeatureConfig, members: int = MEMBERS) -> np.ndarray:
    """(members!, D): the vector's columns for every order of the member slots, the same
    order in every frame; row 0 is the vector as it is. vector[:, orders[k]] is the
    vector with its members reordered. The slots carry no meaning (they go by member id,
    and an episode draws the ids' places in the file at random), so a reordered vector
    has the same label (ADR 0025, note of 2026-12-24)."""
    base = np.arange(vector_size(config, members))
    rows = []
    for order in itertools.permutations(range(members)):
        columns = base.copy()
        for frame in range(config.frames):
            start = SELF + frame * frame_size(members) + LEADER
            for slot, source in enumerate(order):
                columns[start + MEMBER * slot:start + MEMBER * (slot + 1)] = \
                    base[start + MEMBER * source:start + MEMBER * (source + 1)]
        rows.append(columns)
    return np.stack(rows)


def members_of(observations: np.ndarray) -> int:
    members, rest = divmod(observations.shape[-1] - observation_length(0), MEMBER)
    if rest or members < 0:
        raise ValueError(f'an observation of {observations.shape[-1]} numbers is not '
                         f'version {VERSION}')
    return members


def frame_rows(row: int, config: FeatureConfig) -> np.ndarray:
    """The rows of the frames of `row`, the present first; the oldest stands in for rows
    before the first."""
    return np.maximum(row - config.stride * np.arange(config.frames), 0)


def grid(observations: np.ndarray) -> np.ndarray:
    """(..., 2, SIZE, SIZE) from observations (..., length): cost, then seen; cell (i, j)
    is i forward and j to the left, as in offroad_msgs/Observation."""
    start = SELF + frame_size(members_of(observations))
    cells = observations[..., start:start + 2 * SIZE * SIZE]
    return cells.reshape(*observations.shape[:-1], 2, SIZE, SIZE)


def path_points(path: np.ndarray, config: FeatureConfig) -> np.ndarray:
    """(P, 2): points of the path (n, 2), relative to the robot and in order from behind
    it to the far end, at config.path_offsets() m along it from the robot's projection.
    No path gives zeros, a single point that point."""
    offsets = config.path_offsets()
    path = np.asarray(path, dtype=float)
    if len(path) == 0:
        return np.zeros((len(offsets), 2))
    if len(path) == 1:
        return np.repeat(path, len(offsets), axis=0)
    a, b = path[:-1], path[1:]
    d = b - a
    length = np.hypot(d[:, 0], d[:, 1])
    t = np.clip(-(a * d).sum(axis=1) / np.maximum(length ** 2, 1e-12), 0.0, 1.0)
    nearest = a + t[:, None] * d
    i = int(np.argmin(np.hypot(nearest[:, 0], nearest[:, 1])))
    along = np.concatenate([[0.0], np.cumsum(length)])
    s = np.clip(along[i] + t[i] * length[i] + offsets, 0.0, along[-1])
    return np.stack([np.interp(s, along, path[:, 0]), np.interp(s, along, path[:, 1])],
                    axis=-1)


def in_present_frame(frames: np.ndarray, poses: np.ndarray) -> np.ndarray:
    """frames (F, frame_size) as seen, the present first, and the robot's poses
    (F, 3: x, y, yaw) at their rows: the frames with the leader's and the detected
    members' (x, y) moved into the first pose's frame (ADR 0028)."""
    frames = np.array(frames, dtype=np.float64)
    poses = np.asarray(poses, dtype=np.float64)
    if not np.isfinite(poses).all():
        raise ValueError("ego_frames: a frame without the robot's pose")
    members = (frames.shape[1] - LEADER) // MEMBER
    x0, y0, yaw0 = poses[0]
    c0, s0 = np.cos(yaw0), np.sin(yaw0)
    for f in range(1, len(frames)):
        x, y, yaw = poses[f]
        c, s = np.cos(yaw), np.sin(yaw)
        slots = [(0, True)] + [(LEADER + MEMBER * m + 3, frames[f, LEADER + MEMBER * m] > 0.5)
                               for m in range(members)]
        for at, seen in slots:
            if not seen:
                continue
            px, py = frames[f, at], frames[f, at + 1]
            wx, wy = x + c * px - s * py - x0, y + s * px + c * py - y0   # odom, from now
            frames[f, at], frames[f, at + 1] = c0 * wx + s0 * wy, -s0 * wx + c0 * wy
    return frames


def _vector(observations, path, rows, config, poses=None):
    members = members_of(observations)
    frames = observations[rows, SELF:SELF + frame_size(members)]
    if config.ego_frames:
        if poses is None:
            raise ValueError("ego_frames needs the robot's poses")
        frames = in_present_frame(frames, np.asarray(poses)[rows])
    return np.concatenate([observations[rows[0], :SELF], frames.ravel(),
                           path_points(path, config).ravel()]).astype(np.float32)


def features(history: np.ndarray, path: np.ndarray, config: FeatureConfig, poses=None):
    """For the policy node: (vector (D,), grid (2, SIZE, SIZE)) of the last row of
    `history`, the observations received so far (at least the last config.history()),
    oldest first; `path` is the last row's leader path (n, 2); `poses` (n, 3), the
    robot's at each row of `history`, needed with ego_frames."""
    history = np.asarray(history, dtype=np.float32)
    last = len(history) - 1
    return (_vector(history, path, frame_rows(last, config), config, poses),
            grid(history[last]).astype(np.float32))


def episode_features(observations: np.ndarray, paths: np.ndarray,
                     path_lengths: np.ndarray, config: FeatureConfig, rows=None,
                     poses=None):
    """For a recording: (vector (m, D), grid (m, 2, SIZE, SIZE)) of `rows` (all if None),
    from its `vector`, `leader_path` and `leader_path_length`, and with ego_frames its
    `robot_pose`'s x, y and yaw as `poses` (n, 3); the same as features() on the rows up
    to each."""
    observations = np.asarray(observations, dtype=np.float32)
    rows = np.arange(len(observations)) if rows is None else np.asarray(rows, dtype=int)
    vectors = np.zeros((len(rows), vector_size(config, members_of(observations))),
                       dtype=np.float32)
    for i, k in enumerate(rows):
        vectors[i] = _vector(observations, paths[k, :path_lengths[k]],
                             frame_rows(k, config), config, poses)
    return vectors, grid(observations[rows]).astype(np.float32)
