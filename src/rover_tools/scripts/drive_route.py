#!/usr/bin/env python3
"""Drive a repeatable route through MarsYard waypoints (TEST HARNESS).

    ros2 run rover_tools drive_route.py                       # preset 'benchmark'
    ros2 run rover_tools drive_route.py --ros-args -p route:=benchmark_return
    ros2 run rover_tools drive_route.py --ros-args -p waypoints:="['W8','W9','3.0,12.5']"

This node steers using /ground_truth/odom. That is allowed here ONLY because
it is the test harness that moves the rover, so every estimator sees the
same motion. It is not a navigation stack: for real autonomy, replace it
with a planner and controller running on your own estimate.

Presets (chosen to stay on traversable ground; start the sim at start:=S1):
  benchmark        S1 -> W8 -> W9 -> S4               ~23 m
  benchmark_return S1 -> W8 -> W9 -> W8 -> S1         ~30 m, ends where it began
"""

import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

PRESETS = {
    'benchmark': ['W8', 'W9', 'S4'],
    'benchmark_return': ['W8', 'W9', 'W8', 'S1'],
}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DriveRoute(Node):

    def __init__(self):
        super().__init__('drive_route')
        self.declare_parameter('route', 'benchmark')
        self.declare_parameter('waypoints', [''])
        self.declare_parameter('speed', 0.5)
        self.declare_parameter('tolerance', 0.4)
        self.declare_parameter('leg_timeout', 60.0)

        with open(os.path.join(get_package_share_directory('rover_tools'),
                               'config', 'marsyard_map.yaml')) as f:
            m = yaml.safe_load(f)
        named = {**m['starts'], **m['waypoints'], **m['sampling']}

        wps = [w for w in self.get_parameter('waypoints').value if w]
        if not wps:
            wps = PRESETS[self.get_parameter('route').value]
        self.targets = []
        for w in wps:
            if w in named:
                self.targets.append((w, named[w]['x'], named[w]['y']))
            else:
                x, y = (float(v) for v in w.split(','))
                self.targets.append((w, x, y))

        self.speed = float(self.get_parameter('speed').value)
        self.tol = float(self.get_parameter('tolerance').value)
        self.leg_timeout = float(self.get_parameter('leg_timeout').value)
        self.pose = None
        self.idx = 0
        self.leg_start = None
        self.done = False
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_gt, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info('Route: ' + ' -> '.join(t[0] for t in self.targets))

    def on_gt(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        if self.pose is None or self.done:
            return
        if self.leg_start is None:
            self.leg_start = self.now()
        name, tx, ty = self.targets[self.idx]
        x, y, yaw = self.pose
        dist = math.hypot(tx - x, ty - y)
        timed_out = self.now() - self.leg_start > self.leg_timeout
        if dist < self.tol or timed_out:
            if timed_out:
                self.get_logger().warn(f'{name}: not reached in {self.leg_timeout:.0f} s '
                                       f'({dist:.1f} m away), skipping')
            else:
                self.get_logger().info(f'Reached {name}')
            self.idx += 1
            self.leg_start = self.now()
            if self.idx >= len(self.targets):
                self.done = True
                self.pub.publish(Twist())
            return

        err = math.atan2(ty - y, tx - x) - yaw
        err = math.atan2(math.sin(err), math.cos(err))
        cmd = Twist()
        if abs(err) > 0.6:                       # pivot towards the target
            cmd.angular.z = math.copysign(0.5, err)
        else:
            cmd.linear.x = self.speed * max(0.3, math.cos(err)) * min(1.0, dist / 0.8 + 0.3)
            cmd.angular.z = max(-0.6, min(0.6, 1.5 * err))
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = DriveRoute()
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        for _ in range(5):
            node.pub.publish(Twist())
        node.get_logger().info('Route finished, rover stopped.')
    except KeyboardInterrupt:
        node.pub.publish(Twist())
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
