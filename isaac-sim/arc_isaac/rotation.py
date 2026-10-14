"""Fixed-axis roll/pitch/yaw to a quaternion, in plain Python.

SDF `<pose>` and URDF `<origin rpy>` both mean R = Rz(yaw) Ry(pitch) Rx(roll).

The asset builders use this instead of composing `Gf.Rotation` objects.
`Gf.Rotation` multiplies in row-vector order (`A * B` applies A first), which
is the reverse of the matrix product above, and getting it backwards is silent:
a single-axis rotation such as an arena ramp comes out right either way, and
only a multi-axis one such as `camera_optical` is wrong. Computing the
quaternion here removes the trap and lets the unit tests cover it without USD.
"""
import math


def rpy_to_quat(roll, pitch, yaw):
    """(w, x, y, z) for R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def quat_to_matrix(q):
    """3x3 rotation matrix, as row tuples, for a (w, x, y, z) quaternion."""
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


def quat_to_rpy(q):
    """Inverse of rpy_to_quat, in radians."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw
