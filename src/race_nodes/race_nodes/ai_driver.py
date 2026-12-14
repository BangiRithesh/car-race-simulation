"""Waypoint-following autonomous driver node for AI race cars."""

from typing import List, Optional

from geometry_msgs.msg import PoseStamped, Twist
from race_interfaces.msg import RaceStatus
from race_nodes.geometry import distance_2d, yaw_from_quaternion
from race_nodes.track import follow_waypoints, make_loop, Point2D
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class AIDriverNode(Node):
    """Drives an AI car around the CCW waypoint loop at 30 Hz when the race is active."""

    def __init__(self) -> None:
        super().__init__('ai_driver')

        self.declare_parameter('car_name', 'ai1')
        self.declare_parameter('speed', 1.1)
        self.declare_parameter('lane_offset', 0.5)
        self.declare_parameter('chamfer', 1.2)
        self.declare_parameter('half_x', 7.5)
        self.declare_parameter('half_y', 4.0)
        self.declare_parameter('waypoint_spacing', 0.5)
        self.declare_parameter('lookahead_distance', 0.9)
        self.declare_parameter('max_angular_speed', 2.5)
        self.declare_parameter('ignore_race_state', False)
        self.declare_parameter('waypoints_flat', [0.0])

        self.car_name: str = self.get_parameter('car_name').value
        self.speed: float = float(self.get_parameter('speed').value)
        self.lane_offset: float = float(self.get_parameter('lane_offset').value)
        self.chamfer: float = float(self.get_parameter('chamfer').value)
        self.half_x: float = float(self.get_parameter('half_x').value)
        self.half_y: float = float(self.get_parameter('half_y').value)
        self.spacing: float = float(self.get_parameter('waypoint_spacing').value)
        self.lookahead_distance: float = float(
            self.get_parameter('lookahead_distance').value
        )
        self.max_angular_speed: float = float(
            self.get_parameter('max_angular_speed').value
        )
        self.ignore_race_state: bool = bool(self.get_parameter('ignore_race_state').value)

        flat_wps = self.get_parameter('waypoints_flat').value
        if flat_wps and len(flat_wps) >= 4 and len(flat_wps) % 2 == 0:
            self.waypoints: List[Point2D] = [
                (float(flat_wps[i]), float(flat_wps[i + 1]))
                for i in range(0, len(flat_wps), 2)
            ]
        else:
            self.waypoints = make_loop(
                half_x=self.half_x,
                half_y=self.half_y,
                chamfer=self.chamfer,
                lane_offset=self.lane_offset,
                spacing=self.spacing,
            )

        self.target_idx: int = 0
        self.initialized_target: bool = False
        self.current_pos: Optional[Point2D] = None
        self.current_yaw: float = 0.0
        self.race_state: str = 'WAITING'
        self.car_finished: bool = False

        self.cmd_pub = self.create_publisher(Twist, f'/{self.car_name}/cmd_vel', 10)
        self.pose_sub = self.create_subscription(
            PoseStamped, f'/{self.car_name}/ground_truth_pose', self._on_pose, 10
        )

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_sub = self.create_subscription(
            RaceStatus, '/race/status', self._on_status, status_qos
        )

        # 30 Hz control timer
        self.timer = self.create_timer(1.0 / 30.0, self._control_loop)

    def _on_pose(self, msg: PoseStamped) -> None:
        px = msg.pose.position.x
        py = msg.pose.position.y
        q = msg.pose.orientation
        self.current_pos = (px, py)
        self.current_yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)

        if not self.initialized_target and self.waypoints:
            # Pick the nearest waypoint ahead of the car along +x at spawn
            best_idx = 0
            best_dist = float('inf')
            for idx, wp in enumerate(self.waypoints):
                d = distance_2d(self.current_pos, wp)
                if wp[0] >= px and d < best_dist:
                    best_dist = d
                    best_idx = idx
            self.target_idx = best_idx
            self.initialized_target = True

    def _on_status(self, msg: RaceStatus) -> None:
        self.race_state = msg.state
        for st in msg.standings:
            if st.name == self.car_name:
                self.car_finished = st.finished
                break

    def _control_loop(self) -> None:
        cmd = Twist()
        can_drive = self.ignore_race_state or (
            self.race_state == 'RACING' and not self.car_finished
        )
        if not can_drive or self.current_pos is None or not self.waypoints:
            self.cmd_pub.publish(cmd)
            return

        self.target_idx, linear_speed, angular_speed = follow_waypoints(
            self.current_pos,
            self.current_yaw,
            self.waypoints,
            self.target_idx,
            self.speed,
            self.lookahead_distance,
            self.max_angular_speed,
        )
        cmd.linear.x = float(linear_speed)
        cmd.angular.z = float(angular_speed)
        self.cmd_pub.publish(cmd)


def main(args: List[str] | None = None) -> None:
    rclpy.init(args=args)
    node = AIDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
