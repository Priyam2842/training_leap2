#!/usr/bin/env python3
"""Emulate the rocker-bogie differential bar in Gazebo (no sensors needed).

On the real rover a differential bar couples the two rockers so that one goes
up exactly as much as the other goes down, and the chassis pitch is the mean
of the two rocker pitches. Gazebo does not enforce that coupling by itself,
so this node does it with the two rocker position controllers:

    both rocker axes point along -Y of base_link, so the coupling is
        theta_L + theta_R = 0
    keep the free (anti-symmetric) mode where the terrain puts it:
        d = (theta_L - theta_R) / 2
    and command
        theta_L_cmd = +d,   theta_R_cmd = -d

This is part of the simulated *mechanism*, not a sensor: it only reads the
rocker joint angles straight from Gazebo; nothing outside the simulator
should depend on it.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


class RockerDifferential(Node):

    def __init__(self):
        super().__init__('rocker_differential')
        self.declare_parameter('cmd_rate_hz', 50.0)
        self.declare_parameter('limit_rad', 0.32)
        self.limit = float(self.get_parameter('limit_rad').value)
        self.left = None
        self.right = None
        self.create_subscription(JointState, '/sim/joint_states_raw', self.on_js, 50)
        self.pub_l = self.create_publisher(Float64, '/sim/L_Rocker_Joint/cmd_pos', 10)
        self.pub_r = self.create_publisher(Float64, '/sim/R_Rocker_Joint/cmd_pos', 10)
        self.create_timer(1.0 / float(self.get_parameter('cmd_rate_hz').value), self.update)

    def on_js(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name == 'L_Rocker_Joint':
                self.left = pos
            elif name == 'R_Rocker_Joint':
                self.right = pos

    def update(self):
        if self.left is None or self.right is None:
            return
        d = 0.5 * (self.left - self.right)
        d = max(-self.limit, min(self.limit, d))
        self.pub_l.publish(Float64(data=d))
        self.pub_r.publish(Float64(data=-d))


def main():
    rclpy.init()
    node = RockerDifferential()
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
