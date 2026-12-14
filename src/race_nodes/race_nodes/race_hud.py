"""Terminal ANSI dashboard (5 Hz) displaying race countdown, live standings, and winner."""

import sys
from typing import List, Optional

from race_interfaces.msg import RaceStatus
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

BIG_DIGITS = {
    3: [
        ' ██████╗ ',
        ' ╚════██╗',
        '  █████╔╝',
        '  ╚═══██╗',
        ' ██████╔╝',
    ],
    2: [
        ' ██████╗ ',
        ' ╚════██╗',
        '  █████╔╝',
        ' ██╔═══╝ ',
        ' ███████╗',
    ],
    1: [
        '  ██╗ ',
        ' ███║ ',
        ' ╚██║ ',
        '  ██║ ',
        '  ██║ ',
    ],
    0: [
        '  ██████╗  ██████╗ ',
        ' ██╔════╝ ██╔═══██╗',
        ' ██║  ███╗██║   ██║',
        ' ██║   ██║██║   ██║',
        ' ╚██████╔╝╚██████╔╝',
    ],
}


class RaceHudNode(Node):
    """Renders live race standings at 5 Hz using ANSI terminal escape sequences."""

    def __init__(self) -> None:
        super().__init__('race_hud')
        self.latest_status: Optional[RaceStatus] = None

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.sub = self.create_subscription(
            RaceStatus, '/race/status', self._on_status, status_qos
        )
        self.timer = self.create_timer(0.2, self._render)

    def _on_status(self, msg: RaceStatus) -> None:
        self.latest_status = msg

    def _render(self) -> None:
        lines: List[str] = ['\033[2J\033[H']  # Clear screen and move cursor home
        lines.append('\033[1;36m====================================================================\033[0m')
        lines.append('\033[1;37m                ROS 2 GAZEBO HARMONIC CAR RACE HUD                  \033[0m')
        lines.append('\033[1;36m====================================================================\033[0m')

        if self.latest_status is None:
            lines.append('\n  Waiting for /race/status messages...')
            sys.stdout.write('\n'.join(lines) + '\n')
            sys.stdout.flush()
            return

        st = self.latest_status
        state_color = {
            'WAITING': '\033[1;33m',
            'COUNTDOWN': '\033[1;35m',
            'RACING': '\033[1;32m',
            'FINISHED': '\033[1;36m',
        }.get(st.state, '\033[0m')

        lines.append(
            f'  State: {state_color}{st.state}\033[0m    '
            f'Elapsed: \033[1m{st.elapsed:6.2f} s\033[0m    '
            f'Total Laps: \033[1m{st.total_laps}\033[0m'
        )
        lines.append('--------------------------------------------------------------------')

        if st.state == 'COUNTDOWN':
            digit = BIG_DIGITS.get(st.countdown, BIG_DIGITS[1])
            lines.append('')
            for row in digit:
                lines.append(f'                        \033[1;33m{row}\033[0m')
            lines.append('')
            lines.append('--------------------------------------------------------------------')

        lines.append(
            '\033[1m POS  CAR       LAP     NEXT CP   LAST LAP    BEST LAP    GAP / TIME\033[0m'
        )
        lines.append('--------------------------------------------------------------------')

        leader_time = st.standings[0].total_time if st.standings else 0.0
        leader_laps = st.standings[0].laps_completed if st.standings else 0

        for car in st.standings:
            lap_str = f'{car.laps_completed}/{st.total_laps}'
            cp_str = 'DONE' if car.finished else f'CP{car.next_checkpoint}'
            last_str = f'{car.last_lap_time:6.2f}s' if car.last_lap_time > 0.0 else '  --   '
            best_str = f'{car.best_lap_time:6.2f}s' if car.best_lap_time > 0.0 else '  --   '

            if car.position == 1:
                gap_str = f'{car.total_time:6.2f}s (LEAD)' if car.total_time > 0.0 else 'LEADER'
            elif car.laps_completed == leader_laps and car.total_time > 0.0 and leader_time > 0.0:
                gap_str = f'+{max(0.0, car.total_time - leader_time):5.2f}s'
            else:
                lap_diff = max(0, leader_laps - car.laps_completed)
                gap_str = f'-{lap_diff}L' if lap_diff > 0 else 'RACING'

            row_prefix = '\033[1;32m' if car.finished else '\033[0m'
            lines.append(
                f'{row_prefix}  {car.position:<3d} {car.name:<9s} {lap_str:<7s} '
                f'{cp_str:<9s} {last_str:<11s} {best_str:<11s} {gap_str}\033[0m'
            )

        lines.append('====================================================================')
        if st.winner:
            lines.append('')
            lines.append('\033[1;42;30m  ****************************************************************  \033[0m')
            lines.append(
                f'\033[1;42;30m  *                 WINNER: {st.winner.upper():<12s}                       *  \033[0m'
            )
            lines.append('\033[1;42;30m  ****************************************************************  \033[0m')

        sys.stdout.write('\n'.join(lines) + '\n')
        sys.stdout.flush()


def main(args: List[str] | None = None) -> None:
    rclpy.init(args=args)
    node = RaceHudNode()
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
