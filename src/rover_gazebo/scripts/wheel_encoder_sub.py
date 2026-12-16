#!/usr/bin/env python3
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class WheelEncoderSub(Node):

    def __init__(self):
        super().__init__('wheel_encoder_sub')
        self.declare_parameter('log_period_sec', 1.0)
        self.log_period = float(self.get_parameter('log_period_sec').value)
        self.last_log_time = self.get_clock().now()

        self.pos = []
        self.vel = []
        self.name = []

        self.get_logger().info('Wheel_Encoder_Sub node has been started.')
        self.sub = self.create_subscription(
            JointState,
            '/wheel_encoders',
            self.encoder_callback,
            qos_profile_sensor_data,
        )

    def encoder_callback(self, msg: JointState) -> None:
        self.pos = list(msg.position)
        self.vel = list(msg.velocity)
        self.name = list(msg.name)

        now = self.get_clock().now()
        elapsed = (now - self.last_log_time).nanoseconds * 1e-9
        if elapsed >= self.log_period:
            self.get_logger().info(
                f'Name: {self.name}\n'
                f'pos: {self.pos}\n'
                f'vel: {self.vel}'
            )
            self.last_log_time = now


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WheelEncoderSub()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()