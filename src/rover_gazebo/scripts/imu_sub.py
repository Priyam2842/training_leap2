#!/usr/bin/env python3
"""Subscribe to /imu/data (sensor_msgs/Imu) and log/inspect 6-axis readings."""

import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuSubscriber(Node):

    def __init__(self):
        super().__init__('imu_subscriber')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('log_period_sec', 1.0)

        topic = self.get_parameter('imu_topic').get_parameter_value().string_value
        self.log_period = float(self.get_parameter('log_period_sec').value)

        self.msg_count = 0
        self.last_msg = None
        self.last_log_time = self.get_clock().now()

        self.sub = self.create_subscription(
            Imu,
            topic,
            self.on_imu,
            qos_profile_sensor_data,
        )
        self.get_logger().info(f'Subscribed to IMU topic: "{topic}"')

    def on_imu(self, msg: Imu) -> None:
        self.msg_count += 1
        self.last_msg = msg

        now = self.get_clock().now()
        elapsed = (now - self.last_log_time).nanoseconds * 1e-9
        if elapsed >= self.log_period:
            w = msg.angular_velocity
            a = msg.linear_acceleration
            c = msg.angular_velocity_covariance

            accel_norm = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
            self.get_logger().info(
                f'[{msg.header.frame_id}] n={self.msg_count} | '
                f'gyro [rad/s]=({w.x:+.4f}, {w.y:+.4f}, {w.z:+.4f}) | '
                f'accel [m/s^2]=({a.x:+.3f}, {a.y:+.3f}, {a.z:+.3f}) | '
                f'|a|={accel_norm:.3f}'
            )
            self.last_log_time = now


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuSubscriber()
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