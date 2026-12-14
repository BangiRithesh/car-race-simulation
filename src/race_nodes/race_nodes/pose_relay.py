"""Relays Gazebo world dynamic poses (/world_poses) to /<car>/ground_truth_pose."""

from typing import Dict, List, Set

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class PoseRelayNode(Node):
    """Filters /world_poses TFMessage transforms by car model name."""

    def __init__(self) -> None:
        super().__init__('pose_relay')
        self.declare_parameter('car_names', ['player', 'ai1', 'ai2'])
        car_names_param = self.get_parameter('car_names').get_parameter_value().string_array_value
        self.car_names: List[str] = (
            list(car_names_param) if car_names_param else ['player', 'ai1', 'ai2']
        )

        self.pose_pubs: Dict[str, rclpy.publisher.Publisher] = {}
        self.latest_poses: Dict[str, PoseStamped] = {}
        for name in self.car_names:
            self.pose_pubs[name] = self.create_publisher(
                PoseStamped, f'/{name}/ground_truth_pose', 10
            )
            self.declare_parameter(f'spawn_{name}', [0.0, 0.0, 0.0])
            sp = self.get_parameter(f'spawn_{name}').value
            if sp and len(sp) >= 3:
                init_msg = PoseStamped()
                init_msg.header.frame_id = 'world'
                init_msg.pose.position.x = float(sp[0])
                init_msg.pose.position.y = float(sp[1])
                init_msg.pose.position.z = 0.0
                init_msg.pose.orientation.w = 1.0
                self.latest_poses[name] = init_msg

        self.seen_cars: Set[str] = set()

        self.sub = self.create_subscription(
            TFMessage, '/world_poses', self._on_world_poses, 20
        )
        # 30 Hz republish timer so stationary cars on the grid always have an active pose stream
        self.timer = self.create_timer(1.0 / 30.0, self._republish_latest)

    def _on_world_poses(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            frame_parts = tf.child_frame_id.strip('/').replace('::', '/').split('/')
            if not frame_parts or frame_parts[-1] not in self.pose_pubs:
                continue
            car_name = frame_parts[-1]

            pose_msg = PoseStamped()
            pose_msg.header.stamp = tf.header.stamp
            pose_msg.header.frame_id = 'world'
            pose_msg.pose.position.x = tf.transform.translation.x
            pose_msg.pose.position.y = tf.transform.translation.y
            pose_msg.pose.position.z = tf.transform.translation.z
            pose_msg.pose.orientation = tf.transform.rotation
            self.latest_poses[car_name] = pose_msg
            self.pose_pubs[car_name].publish(pose_msg)
            self.seen_cars.add(car_name)

    def _republish_latest(self) -> None:
        now_msg = self.get_clock().now().to_msg()
        for name, pose_msg in self.latest_poses.items():
            if name not in self.seen_cars:
                pose_msg.header.stamp = now_msg
                self.pose_pubs[name].publish(pose_msg)


def main(args: List[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PoseRelayNode()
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
