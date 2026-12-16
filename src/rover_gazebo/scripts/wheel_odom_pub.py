#!/usr/bin/env python3
"""Convert 6-wheel /wheel_encoders (JointState) into /wheel_odom (nav_msgs/Odometry)."""

import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

LEFT_WHEELS = ['L_1_Wheel_Joint', 'L_2_Wheel_Joint', 'L_3_Wheel_Joint']
RIGHT_WHEELS = ['R_1_Wheel_Joint', 'R_2_Wheel_Joint', 'R_3_Wheel_Joint']


class WheelOdomPub(Node):

    def __init__(self):
        super().__init__('wheel_odom_pub')

        # Rover specs: r = 0.110 m, geometric track = 0.759 m (~9% skid-steer factor -> ~0.8273 m),
        # 4096 ticks/rev at 50 Hz, granular soil (WheelSlip + mu ~ 0.65), speeds <= 0.8 m/s, <= 1 rad/s
        self.declare_parameter('encoder_topic', '/wheel_encoders')
        self.declare_parameter('odom_topic', '/wheel_odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('wheel_radius', 0.110)
        self.declare_parameter('wheel_separation', 0.759)
        self.declare_parameter('slip_track_scale', 1.09)
        self.declare_parameter('encoder_ticks_per_rev', 4096)
        self.declare_parameter('max_linear_speed', 0.8)
        self.declare_parameter('max_yaw_rate', 1.0)
        self.declare_parameter('vx_base_variance', 0.04)
        self.declare_parameter('vx_slip_gain', 0.15)
        self.declare_parameter('vyaw_variance', 0.25)

        enc_topic = self.get_parameter('encoder_topic').get_parameter_value().string_value
        odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        self.odom_frame = self.get_parameter('odom_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value

        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        geom_sep = float(self.get_parameter('wheel_separation').value)
        slip_scale = float(self.get_parameter('slip_track_scale').value)
        self.eff_wheel_sep = geom_sep * slip_scale

        self.ticks_per_rev = int(self.get_parameter('encoder_ticks_per_rev').value)
        self.rad_per_tick = (2.0 * math.pi) / self.ticks_per_rev
        self.max_vx = float(self.get_parameter('max_linear_speed').value)
        self.max_vyaw = float(self.get_parameter('max_yaw_rate').value)

        self.vx_base_var = float(self.get_parameter('vx_base_variance').value)
        self.vx_slip_gain = float(self.get_parameter('vx_slip_gain').value)
        self.vyaw_var = float(self.get_parameter('vyaw_variance').value)

        self.prev_pos = None
        self.prev_t = None

        self.create_subscription(JointState, enc_topic, self.on_encoders, qos_profile_sensor_data)
        self.pub_odom = self.create_publisher(Odometry, odom_topic, 20)
        self.get_logger().info(
            f'wheel_odom_pub ready: r={self.wheel_radius:.3f}m, '
            f'eff_sep={self.eff_wheel_sep:.4f}m, ticks/rev={self.ticks_per_rev}'
        )

    def _quantize_angle(self, angle_rad: float) -> float:
        """Snap angle to 4096-tick encoder resolution if input is continuous float."""
        ticks = round(angle_rad / self.rad_per_tick)
        return ticks * self.rad_per_tick

    @staticmethod
    def _clamp(val: float, limit: float) -> float:
        return max(-limit, min(limit, val))

    def on_encoders(self, msg: JointState) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t <= 0.0:
            return

        pos_map = dict(zip(msg.name, msg.position))
        if not all(w in pos_map for w in LEFT_WHEELS + RIGHT_WHEELS):
            return

        curr_pos = {w: self._quantize_angle(pos_map[w]) for w in LEFT_WHEELS + RIGHT_WHEELS}

        if self.prev_pos is not None and self.prev_t is not None and t > self.prev_t:
            dt = t - self.prev_t
            if dt <= 0.0 or dt > 0.5:
                self.prev_pos = curr_pos
                self.prev_t = t
                return

            dtheta_l = sum(curr_pos[w] - self.prev_pos[w] for w in LEFT_WHEELS) / len(LEFT_WHEELS)
            dtheta_r = sum(curr_pos[w] - self.prev_pos[w] for w in RIGHT_WHEELS) / len(RIGHT_WHEELS)

            ds_l = self.wheel_radius * dtheta_l
            ds_r = self.wheel_radius * dtheta_r

            vx = self._clamp(0.5 * (ds_r + ds_l) / dt, self.max_vx)
            vyaw = self._clamp(((ds_r - ds_l) / self.eff_wheel_sep) / dt, self.max_vyaw)

            # Increase vx variance when left/right wheels disagree or speed is high (slip indicator)
            side_diff_speed = abs(ds_r - ds_l) / dt
            vx_var = self.vx_base_var + self.vx_slip_gain * (side_diff_speed ** 2)

            odom = Odometry()
            odom.header.stamp = msg.header.stamp
            odom.header.frame_id = self.odom_frame
            odom.child_frame_id = self.base_frame

            odom.twist.twist.linear.x = vx
            odom.twist.twist.angular.z = vyaw
            

            # Row-major 6x6 twist covariance: [vx, vy, vz, vroll, vpitch, vyaw]
            cov = [0.0] * 36
            cov[0] = vx_var
            cov[35] = self.vyaw_var
            odom.twist.covariance = cov

            self.pub_odom.publish(odom)

        self.prev_pos = curr_pos
        self.prev_t = t


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WheelOdomPub()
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