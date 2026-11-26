"""Small math helpers shared by the controller, planner and ROS node."""

import math


def wrap_angle(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract the yaw (rotation about z) from a quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float):
    """Return (x, y, z, w) for a pure rotation about z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def transform_pose(x, y, yaw, ox, oy, oyaw):
    """Express pose (x, y, yaw) given in frame B in frame A, where
    (ox, oy, oyaw) is the pose of frame B in frame A."""
    c, s = math.cos(oyaw), math.sin(oyaw)
    return ox + c * x - s * y, oy + s * x + c * y, wrap_angle(yaw + oyaw)


def inverse_transform_pose(x, y, yaw, ox, oy, oyaw):
    """Inverse of :func:`transform_pose` (frame A -> frame B)."""
    c, s = math.cos(oyaw), math.sin(oyaw)
    dx, dy = x - ox, y - oy
    return c * dx + s * dy, -s * dx + c * dy, wrap_angle(yaw - oyaw)
