#!/usr/bin/env python3
"""Turn Gazebo's exact joint angles into realistic wheel-encoder readings.

Input  : /sim/joint_states_raw  (sensor_msgs/JointState, exact, from Gazebo)
Outputs: /wheel_encoders        (sensor_msgs/JointState) - the rover's only sensor
             name     : the six wheel joints
             position : accumulated wheel angle [rad], quantised to encoder ticks
             velocity : wheel rate [rad/s] from tick differences (finite difference)
         /wheel_ticks           (std_msgs/Int64MultiArray) - the same reading as
                                  raw tick counts, in the same joint order
         /joint_states          (sensor_msgs/JointState) - for robot_state_publisher
                                  (rockers/bogies exact, wheels = encoder values)

Realism knobs (ROS parameters, see config/wheel_encoders.yaml):
  ticks_per_rev    resolution at the wheel shaft (after the gearbox)
  publish_rate_hz  encoder sampling rate
  tick_drop_prob   probability per sample that one tick is lost on a wheel
                   (models missed edges / electrical noise; 0 disables)
  seed             RNG seed so a run is repeatable

Wheel slip is NOT modelled here - it happens in the physics (WheelSlip plugin),
so encoder odometry drifts the way a real rover's does.
"""

import math
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int64MultiArray, MultiArrayDimension

WHEEL_JOINTS = [
    'L_1_Wheel_Joint', 'L_2_Wheel_Joint', 'L_3_Wheel_Joint',
    'R_1_Wheel_Joint', 'R_2_Wheel_Joint', 'R_3_Wheel_Joint',
]


class WheelEncoderSim(Node):

    def __init__(self):
        super().__init__('wheel_encoder_sim')
        self.declare_parameter('ticks_per_rev', 4096)
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('tick_drop_prob', 0.0)
        self.declare_parameter('seed', 42)

        self.ticks_per_rev = int(self.get_parameter('ticks_per_rev').value)
        self.rad_per_tick = 2.0 * math.pi / self.ticks_per_rev
        rate = float(self.get_parameter('publish_rate_hz').value)
        self.drop_prob = float(self.get_parameter('tick_drop_prob').value)
        self.rng = random.Random(int(self.get_parameter('seed').value))

        self.latest = None            # latest raw JointState
        self.ticks = {}               # accumulated tick counts per wheel
        self.drift = {j: 0 for j in WHEEL_JOINTS}  # ticks lost so far
        self.prev_ticks = None
        self.prev_stamp = None

        self.create_subscription(JointState, '/sim/joint_states_raw', self.on_raw, 50)
        self.pub_enc = self.create_publisher(JointState, '/wheel_encoders', 20)
        self.pub_ticks = self.create_publisher(Int64MultiArray, '/wheel_ticks', 20)
        self.pub_js = self.create_publisher(JointState, '/joint_states', 20)
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(
            f'Wheel encoders: {self.ticks_per_rev} ticks/rev, {rate:.0f} Hz, '
            f'tick_drop_prob={self.drop_prob}')

    def on_raw(self, msg: JointState):
        self.latest = msg
        for name, pos in zip(msg.name, msg.position):
            if name not in WHEEL_JOINTS:
                continue
            # Encoders count edges, so integrate the true angle and quantise.
            self.ticks[name] = math.floor(pos / self.rad_per_tick) - self.drift[name]

        # Republish for robot_state_publisher with encoder-resolution wheels.
        js = JointState()
        js.header = msg.header
        js.name = list(msg.name)
        js.position = [
            self.ticks[n] * self.rad_per_tick if n in self.ticks else p
            for n, p in zip(msg.name, msg.position)
        ]
        self.pub_js.publish(js)

    def on_timer(self):
        if self.latest is None or len(self.ticks) < len(WHEEL_JOINTS):
            return

        if self.drop_prob > 0.0:
            for name in WHEEL_JOINTS:
                if self.rng.random() < self.drop_prob:
                    step = 1 if self.rng.random() < 0.5 else -1
                    self.drift[name] += step
                    self.ticks[name] -= step

        stamp = self.latest.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        ticks = [int(self.ticks[n]) for n in WHEEL_JOINTS]

        vel = [0.0] * len(WHEEL_JOINTS)
        if self.prev_ticks is not None and t > self.prev_stamp:
            dt = t - self.prev_stamp
            vel = [(a - b) * self.rad_per_tick / dt for a, b in zip(ticks, self.prev_ticks)]
        if self.prev_stamp is None or t > self.prev_stamp:
            self.prev_ticks, self.prev_stamp = ticks, t
        else:
            return  # simulation paused / no new data

        enc = JointState()
        enc.header.stamp = stamp
        enc.header.frame_id = 'base_link'
        enc.name = list(WHEEL_JOINTS)
        enc.position = [k * self.rad_per_tick for k in ticks]
        enc.velocity = vel
        self.pub_enc.publish(enc)

        arr = Int64MultiArray()
        arr.layout.dim = [MultiArrayDimension(label='wheel', size=6, stride=6)]
        arr.data = ticks
        self.pub_ticks.publish(arr)


def main():
    rclpy.init()
    node = WheelEncoderSim()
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
