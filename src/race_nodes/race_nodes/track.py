"""Pure track geometry, checkpoint gate definitions, and CCW waypoint loop generator."""

from dataclasses import dataclass
import math
from typing import List, Sequence, Tuple

from race_nodes.geometry import distance_2d, wrap_angle

Point2D = Tuple[float, float]


@dataclass(frozen=True)
class CheckpointGate:
    """Represents a directed line-segment checkpoint gate."""

    index: int
    gate_a: Point2D
    gate_b: Point2D
    direction: Point2D

    @property
    def midpoint(self) -> Point2D:
        """Return the midpoint of the checkpoint gate segment."""
        return (
            0.5 * (self.gate_a[0] + self.gate_b[0]),
            0.5 * (self.gate_a[1] + self.gate_b[1]),
        )


CHECKPOINT_GATES: Tuple[CheckpointGate, ...] = (
    CheckpointGate(0, (0.0, -5.5), (0.0, -2.5), (1.0, 0.0)),   # CP0: Start/Finish (+x)
    CheckpointGate(1, (6.0, 0.0), (9.0, 0.0), (0.0, 1.0)),     # CP1: East lane (+y)
    CheckpointGate(2, (0.0, 2.5), (0.0, 5.5), (-1.0, 0.0)),    # CP2: North lane (-x)
    CheckpointGate(3, (-9.0, 0.0), (-6.0, 0.0), (0.0, -1.0)),  # CP3: West lane (-y)
)

# Track wall bounds (centerlines from section 6)
OUTER_HALF_X = 9.0
OUTER_HALF_Y = 5.5
INNER_HALF_X = 6.0
INNER_HALF_Y = 2.5
WALL_HALF_THICKNESS = 0.1


def make_loop(
    half_x: float = 7.5,
    half_y: float = 4.0,
    chamfer: float = 1.2,
    lane_offset: float = 0.0,
    spacing: float = 0.5,
) -> List[Point2D]:
    """Build an ordered counter-clockwise (CCW) closed loop of waypoints.

    Positive lane_offset shrinks the loop toward the infield.
    Corner chamfers are bounded so that inner-lane waypoints maintain safe clearance
    around the infield corners at (+-6.0, +-2.5).
    """
    rx = half_x - lane_offset
    ry = half_y - lane_offset

    # Limit effective chamfer so inner-lane corners never cut across the infield corner
    max_inner_chamfer_x = max(0.2, rx - INNER_HALF_X - 0.1)
    max_inner_chamfer_y = max(0.2, ry - INNER_HALF_Y - 0.1)
    c = min(chamfer, max_inner_chamfer_x, max_inner_chamfer_y, 0.45 * min(rx, ry))

    # 8 vertices of the chamfered CCW rectangle starting near bottom-center
    vertices: List[Point2D] = [
        (rx - c, -ry),   # Bottom-right before corner
        (rx, -ry + c),   # Right-bottom after corner
        (rx, ry - c),    # Right-top before corner
        (rx - c, ry),    # Top-right after corner
        (-rx + c, ry),   # Top-left before corner
        (-rx, ry - c),   # Left-top after corner
        (-rx, -ry + c),  # Left-bottom before corner
        (-rx + c, -ry),  # Bottom-left after corner
    ]

    # Compute total perimeter and sample evenly at approximately `spacing`
    edges: List[Tuple[Point2D, Point2D, float]] = []
    perimeter = 0.0
    n_verts = len(vertices)
    for i in range(n_verts):
        p0 = vertices[i]
        p1 = vertices[(i + 1) % n_verts]
        length = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        edges.append((p0, p1, length))
        perimeter += length

    num_points = max(8, int(round(perimeter / max(0.05, spacing))))
    step = perimeter / num_points

    waypoints: List[Point2D] = []
    edge_idx = 0
    edge_offset = 0.0

    for k in range(num_points):
        target_dist = k * step
        while edge_idx < len(edges) - 1 and edge_offset + edges[edge_idx][2] < target_dist:
            edge_offset += edges[edge_idx][2]
            edge_idx += 1
        p0, p1, length = edges[edge_idx]
        frac = 0.0 if length <= 1e-9 else (target_dist - edge_offset) / length
        frac = max(0.0, min(1.0, frac))
        wx = p0[0] + frac * (p1[0] - p0[0])
        wy = p0[1] + frac * (p1[1] - p0[1])
        waypoints.append((wx, wy))

    return waypoints


def follow_waypoints(
    position: Point2D,
    yaw: float,
    waypoints: Sequence[Point2D],
    target_idx: int,
    speed: float,
    lookahead: float = 0.9,
    max_angular_speed: float = 2.5,
) -> Tuple[int, float, float]:
    """Return a lookahead target index and smooth forward/turn commands."""
    if not waypoints:
        return 0, 0.0, 0.0

    target_idx %= len(waypoints)
    for _ in range(len(waypoints)):
        if distance_2d(position, waypoints[target_idx]) >= lookahead:
            break
        target_idx = (target_idx + 1) % len(waypoints)

    target = waypoints[target_idx]
    target_yaw = math.atan2(target[1] - position[1], target[0] - position[0])
    heading_error = wrap_angle(target_yaw - yaw)

    slowdown = max(0.35, 1.0 - 0.55 * abs(heading_error))
    linear_speed = max(0.0, speed) * slowdown
    if abs(heading_error) > 1.2:
        angular_speed = 1.8 * heading_error
    else:
        angular_speed = (
            2.0 * linear_speed * math.sin(heading_error) / max(0.1, lookahead)
        )
    angular_speed = max(
        -max_angular_speed, min(max_angular_speed, angular_speed)
    )
    return target_idx, linear_speed, angular_speed


def _point_to_rect_distance(px: float, py: float, hx: float, hy: float) -> float:
    """Return minimum distance from point (px, py) to the boundary of [-hx, hx] x [-hy, hy]."""
    ax = abs(px)
    ay = abs(py)
    # If outside rectangle in either axis, compute Euclidean distance to nearest boundary point
    if ax >= hx and ay >= hy:
        return math.hypot(ax - hx, ay - hy)
    if ax >= hx:
        return ax - hx
    if ay >= hy:
        return ay - hy
    # Inside rectangle: distance to closest of the 4 sides
    return min(hx - ax, hy - ay)


def point_wall_clearance(point: Point2D, include_wall_thickness: bool = False) -> float:
    """Return clearance (m) from a 2D point to the nearest inner or outer track wall."""
    px, py = point
    d_outer = _point_to_rect_distance(px, py, OUTER_HALF_X, OUTER_HALF_Y)
    d_inner = _point_to_rect_distance(px, py, INNER_HALF_X, INNER_HALF_Y)
    raw = min(d_outer, d_inner)
    if include_wall_thickness:
        return raw - WALL_HALF_THICKNESS
    return raw


def min_wall_clearance(points: Sequence[Point2D]) -> float:
    """Return the minimum distance from any point in `points` to any track wall."""
    if not points:
        return 0.0
    return min(point_wall_clearance(pt) for pt in points)
