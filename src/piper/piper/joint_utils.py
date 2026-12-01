#!/usr/bin/env python3
# -*-coding:utf8-*-
"""Pure helpers shared by the Piper nodes and tools (no ROS / SDK imports).

Units on the CAN bus (piper_sdk):
  * joint angles: 0.001 deg
  * end pose position: 0.001 mm, orientation: 0.001 deg
  * gripper stroke: 0.001 mm (i.e. 1e-6 m)
"""
import math

ARM_JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6')

# Joint limits [rad] from piper_description/urdf/piper_description.urdf
# (firmware >= S-V1.6-3).
JOINT_LIMITS = {
    'joint1': (-2.618, 2.618),
    'joint2': (0.0, 3.14),
    'joint3': (-2.967, 0.0),
    'joint4': (-1.745, 1.745),
    'joint5': (-1.22, 1.22),
    'joint6': (-2.0944, 2.0944),
}

# Small tolerance so that commands exactly at the limit (e.g. joint2 = 0.0
# "home") survive float round trips.
LIMIT_TOLERANCE = math.radians(0.5)

_MDEG_PER_RAD = 1000.0 * 180.0 / math.pi
_RAD_PER_MDEG = math.pi / (180.0 * 1000.0)


def mdeg_to_rad(value: float) -> float:
    """CAN joint angle (0.001 deg) -> rad."""
    return value * _RAD_PER_MDEG


def rad_to_mdeg(value: float) -> int:
    """Convert rad to CAN joint angle (0.001 deg), rounded to int."""
    return int(round(value * _MDEG_PER_RAD))


def validate_arm_command(names, positions, limits=JOINT_LIMITS,
                         tolerance=LIMIT_TOLERANCE):
    """Validate a joint command for the six arm joints.

    Returns (ok, result): on success result is a dict joint->rad containing
    all six arm joints; on failure result is a human readable reason.
    A command is rejected if any arm joint is missing (the old behaviour
    silently drove missing joints to 0 rad), non-finite or outside limits.
    """
    if len(names) != len(positions):
        return False, (f'name/position length mismatch '
                       f'({len(names)} vs {len(positions)})')
    cmd = dict(zip(names, positions))
    missing = [j for j in ARM_JOINTS if j not in cmd]
    if missing:
        return False, f'missing joints {missing}'
    out = {}
    for j in ARM_JOINTS:
        q = float(cmd[j])
        if not math.isfinite(q):
            return False, f'{j} is not finite ({q})'
        lo, hi = limits[j]
        if q < lo - tolerance or q > hi + tolerance:
            return False, (f'{j}={q:.4f} rad outside limits '
                           f'[{lo:.4f}, {hi:.4f}]')
        out[j] = q
    return True, out
