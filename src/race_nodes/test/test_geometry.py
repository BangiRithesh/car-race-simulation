"""Unit tests for pure geometry functions (no ROS/Gazebo required)."""

import math

from race_nodes.geometry import segment_crossed, wrap_angle, yaw_from_quaternion


def test_wrap_angle_boundaries() -> None:
    """Verify angle wrapping around 0 and the +-pi boundary."""
    assert math.isclose(wrap_angle(0.0), 0.0, abs_tol=1e-9)
    assert math.isclose(wrap_angle(math.pi - 0.01), math.pi - 0.01, abs_tol=1e-7)
    assert math.isclose(wrap_angle(-math.pi + 0.01), -math.pi + 0.01, abs_tol=1e-7)
    assert math.isclose(wrap_angle(math.pi + 0.2), -math.pi + 0.2, abs_tol=1e-7)
    assert math.isclose(wrap_angle(-math.pi - 0.2), math.pi - 0.2, abs_tol=1e-7)
    assert math.isclose(abs(wrap_angle(math.pi)), math.pi, abs_tol=1e-7)


def test_yaw_from_quaternion() -> None:
    """Verify yaw extraction for pure z-axis rotations."""
    for expected_yaw in (-1.5, -0.5, 0.0, 0.75, 2.1):
        qz = math.sin(expected_yaw / 2.0)
        qw = math.cos(expected_yaw / 2.0)
        computed = yaw_from_quaternion(0.0, 0.0, qz, qw)
        assert math.isclose(computed, expected_yaw, abs_tol=1e-7)


def test_segment_crossed_forward_and_backward() -> None:
    """Forward crossing counts; backward crossing and near-misses do not."""
    gate_a = (0.0, -5.5)
    gate_b = (0.0, -2.5)
    direction = (1.0, 0.0)

    # Forward crossing across CP0 (+x)
    assert segment_crossed((-0.5, -4.0), (0.5, -4.0), gate_a, gate_b, direction) is True

    # Backward crossing (-x) must NOT count
    assert segment_crossed((0.5, -4.0), (-0.5, -4.0), gate_a, gate_b, direction) is False

    # Near-miss outside the segment y-interval [-5.5, -2.5]
    assert segment_crossed((-0.5, -2.0), (0.5, -2.0), gate_a, gate_b, direction) is False
    assert segment_crossed((-0.5, -6.0), (0.5, -6.0), gate_a, gate_b, direction) is False

    # Stopping short of the gate
    assert segment_crossed((-1.0, -4.0), (-0.1, -4.0), gate_a, gate_b, direction) is False
