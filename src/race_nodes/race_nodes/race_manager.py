"""Race manager node: runs state machine, countdown, checkpoint lap timing, and live standings."""

import math
from typing import List, Optional

from geometry_msgs.msg import PoseStamped
from race_interfaces.msg import CarStanding, RaceStatus
from race_nodes.ranking import RaceTracker
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger


class RaceManagerNode(Node):
    """Coordinates race state (WAITING -> COUNTDOWN -> RACING -> FINISHED) and standings."""

    def __init__(self) -> None:
        super().__init__('race_manager')

        self.declare_parameter('car_names', ['player', 'ai1', 'ai2'])
        self.declare_parameter('total_laps', 1)
        self.declare_parameter('auto_start_delay', 5.0)
        self.declare_parameter('race_timeout', 180.0)

        car_names_param = self.get_parameter('car_names').get_parameter_value().string_array_value
        self.car_names: List[str] = (
            list(car_names_param) if car_names_param else ['player', 'ai1', 'ai2']
        )
        self.total_laps: int = int(self.get_parameter('total_laps').value)
        self.auto_start_delay: float = float(self.get_parameter('auto_start_delay').value)
        self.race_timeout: float = float(self.get_parameter('race_timeout').value)

        self.tracker = RaceTracker(self.car_names, total_laps=self.total_laps)
        self.state: str = 'WAITING'
        self.countdown: int = 3
        self.initial_sim_time: Optional[float] = None
        self.countdown_start_time: Optional[float] = None
        self.racing_start_time: Optional[float] = None
        self.race_timeout_logged: bool = False
        self.previous_positions: Optional[dict[str, int]] = None
        self.shutdown_timer = None

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_pub = self.create_publisher(RaceStatus, '/race/status', status_qos)

        for name in self.car_names:
            self.create_subscription(
                PoseStamped,
                f'/{name}/ground_truth_pose',
                lambda msg, cname=name: self._on_car_pose(cname, msg),
                10,
            )

        self.start_srv = self.create_service(
            Trigger, '/race/start', self._on_start_service
        )

        # 10 Hz status update timer
        self.timer = self.create_timer(0.1, self._on_timer)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _transition_to(self, new_state: str, now_s: float) -> None:
        if self.state == new_state:
            return
        self.state = new_state
        if new_state == 'COUNTDOWN':
            self.countdown_start_time = now_s
            self.countdown = 3
        elif new_state == 'RACING':
            self.racing_start_time = now_s
            self.countdown = 0
            self.previous_positions = self._get_positions()
        elif new_state == 'FINISHED':
            self.get_logger().info(
                f'Race finished. Winner: {self.tracker.winner or "N/A"}'
            )
            self._publish_status()
            self.shutdown_timer = self.create_timer(1.5, self._shutdown_after_finish)
            return
        self._publish_status()

    def _get_positions(self) -> dict[str, int]:
        return {
            standing.name: standing.position
            for standing in self.tracker.compute_standings()
        }

    def _log_overtakes(self) -> None:
        positions = self._get_positions()
        if self.previous_positions is not None:
            for name, position in positions.items():
                previous_position = self.previous_positions.get(name, position)
                overtaken = [
                    other
                    for other, other_position in positions.items()
                    if other != name
                    and previous_position
                    > self.previous_positions.get(other, other_position)
                    and position < other_position
                ]
                if overtaken:
                    self.get_logger().info(
                        f'{name} overtook {", ".join(overtaken)}.'
                    )
        self.previous_positions = positions

    def _shutdown_after_finish(self) -> None:
        if self.shutdown_timer is not None:
            self.shutdown_timer.cancel()
        rclpy.shutdown()

    def _on_start_service(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        del request
        now_s = self._now_sec()
        if self.state == 'WAITING':
            self._transition_to('COUNTDOWN', now_s)
            response.success = True
            response.message = 'Countdown started.'
        else:
            response.success = False
            response.message = f'Cannot start: race is already in state {self.state}.'
        return response

    def _on_car_pose(self, car_name: str, msg: PoseStamped) -> None:
        sim_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if sim_t <= 0.0:
            sim_t = self._now_sec()

        pos = (msg.pose.position.x, msg.pose.position.y)
        self.tracker.update_car_pose(
            car_name, pos, sim_t, is_racing=(self.state == 'RACING')
        )
        if self.state == 'RACING':
            self._log_overtakes()

        if self.state == 'RACING' and self.tracker.all_finished():
            self._transition_to('FINISHED', sim_t)

    def _on_timer(self) -> None:
        now_s = self._now_sec()
        if now_s <= 0.0:
            return

        if self.initial_sim_time is None:
            self.initial_sim_time = now_s

        if self.state == 'WAITING':
            if self.auto_start_delay > 0.0 and (
                now_s - self.initial_sim_time >= self.auto_start_delay
            ):
                self._transition_to('COUNTDOWN', now_s)

        elif self.state == 'COUNTDOWN' and self.countdown_start_time is not None:
            dt = now_s - self.countdown_start_time
            if dt >= 3.0:
                self._transition_to('RACING', now_s)
                return
            new_cd = max(1, 3 - int(math.floor(dt)))
            if new_cd != self.countdown:
                self.countdown = new_cd

        elif self.state == 'RACING' and self.racing_start_time is not None:
            elapsed = now_s - self.racing_start_time
            if elapsed >= self.race_timeout and not self.race_timeout_logged:
                self.race_timeout_logged = True
                self.get_logger().warn(
                    'Race is taking longer than expected; continuing until all cars finish.'
                )

        self._publish_status()

    def _publish_status(self) -> None:
        now_msg = self.get_clock().now().to_msg()
        now_s = self._now_sec()

        msg = RaceStatus()
        msg.stamp = now_msg
        msg.state = self.state
        msg.countdown = int(self.countdown) if self.state == 'COUNTDOWN' else 0
        msg.total_laps = int(self.total_laps)
        if self.state in ('RACING', 'FINISHED') and self.racing_start_time is not None:
            msg.elapsed = float(max(0.0, now_s - self.racing_start_time))
        else:
            msg.elapsed = 0.0
        msg.winner = self.tracker.winner if self.tracker.all_finished() else ''

        ordered = self.tracker.compute_standings()
        standings_msgs: List[CarStanding] = []
        for st in ordered:
            cs = CarStanding()
            cs.name = st.name
            cs.position = int(st.position)
            cs.laps_completed = int(st.laps_completed)
            cs.next_checkpoint = int(st.next_checkpoint)
            cs.last_lap_time = float(st.last_lap_time)
            cs.best_lap_time = float(st.best_lap_time)
            cs.total_time = float(st.total_time)
            cs.finished = bool(st.finished)
            standings_msgs.append(cs)

        msg.standings = standings_msgs
        self.status_pub.publish(msg)


def main(args: List[str] | None = None) -> None:
    rclpy.init(args=args)
    node = RaceManagerNode()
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
