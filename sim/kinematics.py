"""Sagittal inverse kinematics shared by the virtual ROS service and actions."""

from math import acos, atan2, cos, hypot, sin

from sim.engine import clamp, number


def solve_leg_xz(x: object, z: object) -> tuple[float, float]:
    """Return hip and knee angles for a foot relative to its hip, in SI units."""
    x = number(x, -0.23, 0.23)
    z = number(z, -0.23, -0.01)
    if x is None:
        raise ValueError("leg x must be between -0.23 and 0.23")
    if z is None:
        raise ValueError("leg z must be between -0.23 and -0.01")
    upper, lower = 0.11, 0.12
    distance = hypot(x, z)
    if not abs(upper - lower) <= distance <= upper + lower:
        raise ValueError("foot target is outside its workspace")
    cosine = (x**2 + z**2 - upper**2 - lower**2) / (2 * upper * lower)
    knee = acos(clamp(cosine, -1, 1))
    hip = atan2(x, -z) - atan2(lower * sin(knee), upper + lower * cos(knee))
    return hip, knee
