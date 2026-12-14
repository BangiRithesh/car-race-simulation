"""Unit tests for track waypoint generation and wall clearance."""

import math

from race_nodes.geometry import distance_2d, wrap_angle
from race_nodes.ranking import RaceTracker
from race_nodes.track import (
    follow_waypoints,
    make_loop,
    min_wall_clearance,
    point_wall_clearance,
)


def _signed_polygon_area(pts: list[tuple[float, float]]) -> float:
    area = 0.0
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        area += x0 * y1 - x1 * y0
    return 0.5 * area


def test_make_loop_is_closed_and_ccw() -> None:
    """Verify make_loop returns a closed counter-clockwise loop with uniform spacing."""
    wps = make_loop(half_x=7.5, half_y=4.0, chamfer=1.2, lane_offset=0.0, spacing=0.5)
    assert len(wps) >= 40

    # Signed area > 0 confirms counter-clockwise ordering
    assert _signed_polygon_area(wps) > 0.0

    # Check uniform spacing around the closed loop (including wrap-around edge)
    spacings = [
        distance_2d(wps[i], wps[(i + 1) % len(wps)]) for i in range(len(wps))
    ]
    for s in spacings:
        assert math.isclose(s, 0.5, rel_tol=0.15)


def test_min_wall_clearance_both_ai_lanes() -> None:
    """Every waypoint of both AI lanes (+0.5 and -0.5) stays >= 0.45 m from every wall."""
    inner_lane = make_loop(half_x=7.5, half_y=4.0, chamfer=1.2, lane_offset=0.5, spacing=0.5)
    outer_lane = make_loop(half_x=7.5, half_y=4.0, chamfer=1.2, lane_offset=-0.5, spacing=0.5)

    assert min_wall_clearance(inner_lane) >= 0.45
    assert min_wall_clearance(outer_lane) >= 0.45


def test_ai_lookahead_drivers_complete_one_lap_without_wall_contact() -> None:
    """Both configured AI lanes follow the circuit and cross all four gates in order."""
    lanes = (
        ('ai1', 0.5, 2.0, (-1.0, -3.5)),
        ('ai1', 0.5, 3.2, (-1.0, -3.5)),
        ('ai2', -0.5, 2.2, (-1.0, -4.5)),
        ('ai2', -0.5, 3.4, (-1.0, -4.5)),
    )
    dt = 0.01

    for car_name, lane_offset, speed, spawn in lanes:
        waypoints = make_loop(lane_offset=lane_offset, spacing=0.5)
        tracker = RaceTracker([car_name], total_laps=1)
        position = spawn
        yaw = 0.0
        linear_speed = 0.0
        angular_speed = 0.0
        target_idx = min(
            (i for i, point in enumerate(waypoints) if point[0] >= position[0]),
            key=lambda i: distance_2d(position, waypoints[i]),
        )
        tracker.update_car_pose(car_name, position, 0.0)
        minimum_clearance = float('inf')

        for step in range(6000):
            target_idx, linear_target, angular_target = follow_waypoints(
                position, yaw, waypoints, target_idx, speed
            )
            linear_speed += max(-3.0 * dt, min(3.0 * dt, linear_target - linear_speed))
            angular_speed += max(
                -6.0 * dt, min(6.0 * dt, angular_target - angular_speed)
            )
            position = (
                position[0] + linear_speed * math.cos(yaw) * dt,
                position[1] + linear_speed * math.sin(yaw) * dt,
            )
            yaw = wrap_angle(yaw + angular_speed * dt)
            sim_time = (step + 1) * dt
            minimum_clearance = min(minimum_clearance, point_wall_clearance(position))
            tracker.update_car_pose(car_name, position, sim_time)

            if tracker.cars[car_name].finished:
                break

        assert tracker.cars[car_name].finished
        assert tracker.cars[car_name].laps_completed == 1
        assert tracker.winner == car_name
        assert minimum_clearance > 0.4
