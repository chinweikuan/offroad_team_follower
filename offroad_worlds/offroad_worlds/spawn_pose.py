"""Spawn pose that puts the robot flat on the terrain, with all wheels down.

Dropped level onto a slope, the robot lands on one wheel first, keeps rotating after
the others touch down and can tip over (ADR 0004). This pose starts it parallel to the
ground instead: a plane fitted to the ground under the wheel contacts sets roll and
pitch, and z puts the lowest contact a small margin above the ground.
"""

import math

import numpy as np

# Wheel contact points of the simulation stand-in in its own frame (x forward, y left),
# from drive_track and drive_wheelbase in offroad_description/urdf/go2_constants.xacro.
WHEEL_CONTACTS = ((0.22, 0.22), (0.22, -0.22), (-0.22, 0.22), (-0.22, -0.22))


def aligned_pose(terrain, x: float, y: float, yaw: float,
                 contacts=WHEEL_CONTACTS, margin: float = 0.02):
    """Return (z, roll, pitch) for spawning at (x, y) facing yaw.

    terrain: anything with height(x, y), such as Terrain or DemTerrain.
    contacts: wheel contact points in the robot frame, in meters.
    margin: gap between the fitted ground plane and the wheels, in meters.
    """
    u = np.array([c[0] for c in contacts], dtype=float)
    v = np.array([c[1] for c in contacts], dtype=float)
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    ground = terrain.height(x + u * cos_yaw - v * sin_yaw, y + u * sin_yaw + v * cos_yaw)

    # Ground plane z = a + b u + d v, in the robot's frame rotated by yaw.
    design = np.column_stack([np.ones_like(u), u, v])
    a, b, d = np.linalg.lstsq(design, ground, rcond=None)[0]
    # Body z axis = plane normal (-b, -d, 1) / n, with rotation yaw * pitch * roll.
    pitch = -math.atan(b)                     # nose up when the ground rises ahead
    roll = math.asin(d / math.sqrt(1.0 + b * b + d * d))
    # Where the ground is not planar, lift until no contact starts below the ground.
    lift = max(0.0, float(np.max(ground - design @ np.array([a, b, d]))))
    return float(a) + margin + lift, roll, pitch
