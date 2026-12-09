#!/usr/bin/env python3
"""Drive a repeatable open-loop pattern on /cmd_vel (timed in simulation time).

    ros2 run rover_tools drive_pattern.py --ros-args -p pattern:=square
    patterns: straight | square | figure8 | slalom | spin

Every estimator sees the same motion, so results are comparable. The pattern is
open loop (timed velocity commands): the rover will NOT trace a perfect shape
on the MarsYard. That is the point - your estimator has to track what really
happened, and the ground truth tells you how well it did.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

V = 0.5   # m/s
W = 0.5   # rad/s


def segments(pattern):
    """List of (duration_s, v, w)."""
    if pattern == 'straight':
        return [(20.0, V, 0.0)]
    if pattern == 'square':                    # 4 x (4 m side + 90 deg pivot)
        return [(8.0, V, 0.0), (math.pi / 2 / W, 0.0, W)] * 4
    if pattern == 'figure8':                   # two opposite circles, r = 1.5 m
        t = 2 * math.pi * 1.5 / V
        return [(t, V, V / 1.5), (t, V, -V / 1.5)]
    if pattern == 'slalom':
        return [(3.0, V, 0.4), (3.0, V, -0.4)] * 5
    if pattern == 'spin':                      # in-place rotations: hardest for skid steer
        return [(2 * math.pi / W, 0.0, W), (2 * math.pi / W, 0.0, -W)]
    raise ValueError(f'unknown pattern {pattern}')


class DrivePattern(Node):

    def __init__(self):
        super().__init__('drive_pattern')
        self.declare_parameter('pattern', 'square')
        self.declare_parameter('start_delay', 2.0)
        self.pattern = self.get_parameter('pattern').value
        self.plan = segments(self.pattern)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.t0 = None
        self.done = False
        self.delay = float(self.get_parameter('start_delay').value)
        self.create_timer(0.05, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        if self.now() == 0.0:          # /clock not received yet
            return
        if self.t0 is None:
            self.t0 = self.now() + self.delay
            self.get_logger().info(f"Pattern '{self.pattern}': {len(self.plan)} segments, "
                                   f'{sum(s[0] for s in self.plan):.1f} s')
        t = self.now() - self.t0
        cmd = Twist()
        if t >= 0.0:
            for dur, v, w in self.plan:
                if t < dur:
                    cmd.linear.x, cmd.angular.z = v, w
                    break
                t -= dur
            else:
                self.done = True
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = DrivePattern()
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        for _ in range(5):
            node.pub.publish(Twist())
        node.get_logger().info('Pattern finished, rover stopped.')
    except KeyboardInterrupt:
        node.pub.publish(Twist())
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
