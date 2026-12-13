"""The observation as one vector of numbers, the policy network's input.

Layout (VERSION 1), in this order:

    self      4   linear velocity (m/s), angular velocity (rad/s), roll, pitch (rad)
    leader    2   x, y (m)
    members   5 per member: detected (0/1), near (0/1), far (0/1), x, y (m)
    cost      SIZE * SIZE   terrain cost / 254, so lethal is 1 (row-major, as in the message)
    seen      SIZE * SIZE   fraction seen, 0 to 1

Other scaling (for example dividing distances) is left to training, which can compute it
from recorded data. Change VERSION whenever the layout changes, so recorded data is not
read with the wrong one.

VERSION also tells what a recording holds besides the vector. Version 2 adds the leader's
path (ADR 0022), recorded beside the vector as `leader_path`; the vector is the same as
in version 1. The network's input, with past frames and the path, is built from these by
offroad_learning's features.
"""

import numpy as np

from offroad_observation.terrain_grid import SIZE

VERSION = 2
NEAR, FAR = 1, 2  # offroad_msgs/PersonDetection zones
SELF, LEADER, MEMBER = 4, 2, 5


def length(members: int) -> int:
    return SELF + LEADER + MEMBER * members + 2 * SIZE * SIZE


def from_message(msg) -> np.ndarray:
    """The vector of an offroad_msgs/Observation."""
    parts = [
        [msg.linear_velocity, msg.angular_velocity, msg.roll, msg.pitch],
        [msg.leader_x, msg.leader_y],
    ]
    for m in msg.members:
        parts.append([float(m.detected), float(m.zone == NEAR), float(m.zone == FAR),
                      m.x, m.y])
    parts.append(np.minimum(np.asarray(msg.terrain_cost, dtype=np.float32) / 254.0, 1.0))
    parts.append(np.asarray(msg.terrain_seen, dtype=np.float32))
    return np.concatenate([np.asarray(p, dtype=np.float32) for p in parts])
