"""Low-latency player teleop using Gazebo key events or an optional terminal."""

import select
import sys
import termios
import time
import tty
from typing import List, Optional

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32


class TeleopCarNode(Node):
    """Publishes smoothed player commands from Gazebo or terminal keypresses."""

    def __init__(self) -> None:
        super().__init__('teleop_car')
        self.declare_parameter('max_speed', 2.5)
        self.declare_parameter('reverse_speed', 0.8)
        self.declare_parameter('steering_speed', 1.5)
        self.declare_parameter('linear_acceleration', 3.0)
        self.declare_parameter('angular_acceleration', 6.0)
        self.declare_parameter('key_timeout', 0.75)
        self.declare_parameter('read_stdin', True)

        self.max_speed: float = float(self.get_parameter('max_speed').value)
        self.reverse_speed: float = float(self.get_parameter('reverse_speed').value)
        self.steering_speed: float = float(self.get_parameter('steering_speed').value)
        self.linear_acceleration: float = float(
            self.get_parameter('linear_acceleration').value
        )
        self.angular_acceleration: float = float(
            self.get_parameter('angular_acceleration').value
        )
        self.key_timeout: float = float(self.get_parameter('key_timeout').value)
        self.read_stdin: bool = bool(self.get_parameter('read_stdin').value)

        self.drive_direction = 0
        self.steer_direction = 0
        self.last_drive_key_time: Optional[float] = None
        self.last_steer_key_time: Optional[float] = None
        self.command_speed = 0.0
        self.command_steering = 0.0
        self.measured_speed: Optional[float] = None
        self.hard_brake = False
        self.should_quit = False
        self.last_tick_time = time.monotonic()

        self.pub = self.create_publisher(Twist, '/player/cmd_vel_raw', 10)
        self.key_sub = self.create_subscription(
            Int32, '/keyboard/keypress', self._on_keypress, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/player/odom', self._on_odom, 10
        )
        self.timer = self.create_timer(1.0 / 50.0, self._tick)

    def _on_odom(self, msg: Odometry) -> None:
        speed = float(msg.twist.twist.linear.x)
        self.measured_speed = 0.0 if abs(speed) < 0.005 else speed

    def _on_keypress(self, msg: Int32) -> None:
        self._handle_keycode(int(msg.data), time.monotonic())

    def _handle_keycode(self, key: int, now: float) -> None:
        if key in (ord('w'), ord('W')):
            self.drive_direction = 1
            self.last_drive_key_time = now
        elif key in (ord('s'), ord('S')):
            self.drive_direction = -1
            self.last_drive_key_time = now
        elif key in (ord('a'), ord('A')):
            self.steer_direction = 1
            self.last_steer_key_time = now
        elif key in (ord('d'), ord('D')):
            self.steer_direction = -1
            self.last_steer_key_time = now
        elif key == 32:
            self.drive_direction = 0
            self.steer_direction = 0
            self.last_drive_key_time = None
            self.last_steer_key_time = None
            self.hard_brake = True

    def _read_terminal_keys(self) -> List[str]:
        if not self.read_stdin:
            return []
        keys: List[str] = []
        while select.select([sys.stdin], [], [], 0.0)[0]:
            ch = sys.stdin.read(1)
            if ch:
                keys.append(ch.lower())
        return keys

    def _handle_terminal_key(self, key: str, now: float) -> None:
        if key == 'q':
            self.should_quit = True
        elif key in ('w', 's', 'a', 'd', ' '):
            keycode = ord(key) if key != ' ' else 32
            self._handle_keycode(keycode, now)

    @staticmethod
    def _approach(current: float, target: float, max_delta: float) -> float:
        if target > current:
            return min(target, current + max_delta)
        return max(target, current - max_delta)

    def _tick(self) -> None:
        now = time.monotonic()
        for key in self._read_terminal_keys():
            self._handle_terminal_key(key, now)

        if (
            self.last_drive_key_time is None
            or now - self.last_drive_key_time > self.key_timeout
        ):
            self.drive_direction = 0
        if (
            self.last_steer_key_time is None
            or now - self.last_steer_key_time > self.key_timeout
        ):
            self.steer_direction = 0

        dt = min(0.1, max(0.0, now - self.last_tick_time))
        self.last_tick_time = now
        target_speed = (
            self.max_speed
            if self.drive_direction > 0
            else -self.reverse_speed if self.drive_direction < 0 else 0.0
        )
        target_steering = self.steer_direction * self.steering_speed

        if self.hard_brake:
            self.command_speed = 0.0
            self.command_steering = 0.0
            self.hard_brake = False
        else:
            self.command_speed = self._approach(
                self.command_speed, target_speed, self.linear_acceleration * dt
            )
            self.command_steering = self._approach(
                self.command_steering,
                target_steering,
                self.angular_acceleration * dt,
            )

        msg = Twist()
        msg.linear.x = self.command_speed
        msg.angular.z = self.command_steering
        self.pub.publish(msg)

def main(args: List[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TeleopCarNode()

    old_settings: Optional[List] = None
    if node.read_stdin and sys.stdin.isatty():
        old_settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

    if node.read_stdin:
        sys.stdout.write(
            '\nPlayer controls: hold W to drive, A/D to steer, '
            'S to reverse, Space to brake, Q to quit.\n'
        )
        sys.stdout.flush()

    try:
        while rclpy.ok() and not node.should_quit:
            rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        if old_settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
