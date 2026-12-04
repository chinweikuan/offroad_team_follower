import math

import numpy as np
import pytest

from offroad_worlds.dem import DemTerrain
from offroad_worlds.spawn_pose import WHEEL_CONTACTS, aligned_pose


class Plane:
    """z = tan(slope) * x: rises toward +x."""

    def __init__(self, slope_deg):
        self.k = math.tan(math.radians(slope_deg))

    def height(self, x, y):
        return self.k * np.asarray(x, dtype=float) + 0.0 * np.asarray(y, dtype=float)


def contacts_in_world(x, y, z, roll, pitch, yaw):
    """World positions of the wheel contacts for a spawn pose (rotation yaw * pitch * roll)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    rotation = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
    local = np.array([[u, v, 0.0] for u, v in WHEEL_CONTACTS])
    return local @ rotation.T + [x, y, z]


def test_flat_ground_is_level():
    z, roll, pitch = aligned_pose(Plane(0), 0, 0, 0)
    assert (z, roll, pitch) == pytest.approx((0.02, 0.0, 0.0))


@pytest.mark.parametrize('yaw_deg, roll_deg, pitch_deg', [
    (0, 0, -20),     # facing uphill: nose up
    (180, 0, 20),    # facing downhill: nose down
    (90, -20, 0),    # facing +y, so the uphill side (+x) is on the right: right side up
])
def test_tilts_with_a_plane(yaw_deg, roll_deg, pitch_deg):
    z, roll, pitch = aligned_pose(Plane(20), 0, 0, math.radians(yaw_deg))
    assert math.degrees(roll) == pytest.approx(roll_deg, abs=1e-6)
    assert math.degrees(pitch) == pytest.approx(pitch_deg, abs=1e-6)


@pytest.mark.parametrize('yaw_deg', [0, 45, 90, 180])
def test_on_real_terrain_every_wheel_starts_just_above_the_ground(yaw_deg):
    terrain = DemTerrain()
    yaw = math.radians(yaw_deg)
    pose = aligned_pose(terrain, 0.0, 0.0, yaw)
    points = contacts_in_world(0.0, 0.0, *pose, yaw)
    clearance = points[:, 2] - terrain.height(points[:, 0], points[:, 1])
    assert clearance.min() > 0.0
    assert clearance.max() < 0.05
