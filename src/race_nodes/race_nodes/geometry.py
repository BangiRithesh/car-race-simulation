"""Pure 2D geometry utilities for angle wrapping, yaw extraction, and gate crossing."""

import math
from typing import Tuple

Point2D = Tuple[float, float]


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to the interval [-pi, pi]."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped == -math.pi and angle > 0.0:
        return math.pi
    return wrapped


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Compute planar yaw angle (radians) from a quaternion (x, y, z, w)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _cross_2d(u: Point2D, v: Point2D) -> float:
    """Return the 2D scalar cross product u_x * v_y - u_y * v_x."""
    return u[0] * v[1] - u[1] * v[0]


def segment_crossed(
    prev: Point2D,
    curr: Point2D,
    gate_a: Point2D,
    gate_b: Point2D,
    direction: Point2D,
) -> bool:
    """Return True iff segment prev->curr intersects gate_a->gate_b in the forward direction."""
    move = (curr[0] - prev[0], curr[1] - prev[1])
    gate = (gate_b[0] - gate_a[0], gate_b[1] - gate_a[1])

    # Must move strictly in the required forward crossing direction
    forward_dot = move[0] * direction[0] + move[1] * direction[1]
    if forward_dot <= 1e-9:
        return False

    denom = _cross_2d(move, gate)
    if abs(denom) < 1e-12:
        return False

    diff = (gate_a[0] - prev[0], gate_a[1] - prev[1])
    t = _cross_2d(diff, gate) / denom
    u = _cross_2d(diff, move) / denom

    eps = 1e-7
    return (-eps <= t <= 1.0 + eps) and (-eps <= u <= 1.0 + eps)


def distance_2d(a: Point2D, b: Point2D) -> float:
    """Return Euclidean distance between two 2D points."""
    return math.hypot(b[0] - a[0], b[1] - a[1])
