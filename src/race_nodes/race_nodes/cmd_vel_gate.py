"""Safety and race-state gate for player velocity commands.

Routes /player/cmd_vel_raw to /player/cmd_vel.
"""

from typing import List, Optional

from geometry_msgs.msg import Twist
from race_interfaces.msg import RaceStatus
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time


class CmdVelGateNode(Node):
    """Blocks player commands outside RACING, clamps velocities, and zeroes on timeout."""

    def __init__(self) -> None:
        super().__init__('cmd_vel_gate')
        self.declare_parameter('player_max_speed', 2.5)
        self.declare_parameter('max_angular_speed', 3.0)
        self.declare_parameter('command_timeout', 0.35)

        self.player_max_speed: float = float(self.get_parameter('player_max_speed').value)
        self.max_angular_speed: float = float(self.get_parameter('max_angular_speed').value)
        self.command_timeout: float = float(self.get_parameter('command_timeout').value)

        self.race_state: str = 'WAITING'
        self.player_finished: bool = False
        self.last_raw_cmd: Twist = Twist()
        self.last_cmd_time: Optional[Time] = None

        self.cmd_pub = self.create_publisher(Twist, '/player/cmd_vel', 10)
        self.raw_sub = self.create_subscription(
            Twist, '/player/cmd_vel_raw', self._on_raw_cmd, 10
        )

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_sub = self.create_subscription(
            RaceStatus, '/race/status', self._on_status, status_qos
        )

        self.timer = self.create_timer(1.0 / 50.0, self._publish_gated)

    def _on_raw_cmd(self, msg: Twist) -> None:
        self.last_raw_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def _on_status(self, msg: RaceStatus) -> None:
        self.race_state = msg.state
        for st in msg.standings:
            if st.name == 'player':
                self.player_finished = st.finished
                break

    def _publish_gated(self) -> None:
        out = Twist()
        if self.race_state != 'RACING' or self.player_finished or self.last_cmd_time is None:
            self.cmd_pub.publish(out)
            return

        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        if age > self.command_timeout:
            self.cmd_pub.publish(out)
            return

        out.linear.x = max(
            -self.player_max_speed,
            min(self.player_max_speed, float(self.last_raw_cmd.linear.x)),
        )
        out.angular.z = max(
            -self.max_angular_speed,
            min(self.max_angular_speed, float(self.last_raw_cmd.angular.z)),
        )
        self.cmd_pub.publish(out)


def main(args: List[str] | None = None) -> None:
    rclpy.init(args=args)
    node = CmdVelGateNode()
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
