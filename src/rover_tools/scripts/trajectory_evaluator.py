#!/usr/bin/env python3
"""Evaluate a pose estimate against Gazebo ground truth.

    ros2 run rover_tools trajectory_evaluator.py --ros-args \
        -p estimate_topic:=/odometry/wheel -p output_csv:=~/a1_run1.csv

How it works
  * The estimate is assumed to live in its own frame (e.g. 'odom', which starts
    wherever the rover was switched on). On the first estimate message the
    evaluator computes the 2D transform that puts the estimate's first pose on
    top of the ground-truth pose at the same instant ("first-pose alignment").
    Set align:=false if your estimate is already in the MarsYard 'world' frame
    (e.g. after landmark or map-based localisation).
  * Every estimate message is matched with the ground-truth pose closest in
    time (both use simulation time).
  * Errors are 2D (x, y, yaw); height is ignored.

Outputs
  /eval/ground_truth_path, /eval/estimate_path  (nav_msgs/Path, in the estimate's
                                                  frame - overlay them in RViz)
  /eval/error   (std_msgs/Float64MultiArray: [position_error_m, yaw_error_deg,
                 distance_travelled_m])
  A summary on the console every `report_period` seconds and at shutdown, and
  optionally a CSV with one row per estimate message.
"""

import bisect
import csv
import math
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    """SE(2) a * b with poses as (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def stamp_sec(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class TrajectoryEvaluator(Node):

    def __init__(self):
        super().__init__('trajectory_evaluator')
        self.declare_parameter('estimate_topic', '/odometry/filtered')
        self.declare_parameter('ground_truth_topic', '/ground_truth/odom')
        self.declare_parameter('align', True)
        self.declare_parameter('output_csv', '')
        self.declare_parameter('report_period', 10.0)
        self.declare_parameter('max_time_offset', 0.05)

        self.align = bool(self.get_parameter('align').value)
        self.max_dt = float(self.get_parameter('max_time_offset').value)
        csv_path = os.path.expanduser(str(self.get_parameter('output_csv').value))

        self.gt_t, self.gt_pose = [], []          # sorted by time
        self.T_world_est = None                   # alignment transform
        self.frame = None
        self.errors = []                          # (t, pos_err, yaw_err)
        self.distance = 0.0
        self.last_gt_xy = None

        self.gt_path = Path()
        self.est_path = Path()

        self.csv = None
        self.closed = False
        if csv_path:
            self.csv_file = open(csv_path, 'w', newline='')
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(['t', 'gt_x', 'gt_y', 'gt_yaw', 'est_x', 'est_y', 'est_yaw',
                               'pos_err', 'yaw_err_deg', 'distance'])

        est_topic = self.get_parameter('estimate_topic').value
        self.create_subscription(Odometry, self.get_parameter('ground_truth_topic').value,
                                 self.on_gt, 50)
        self.create_subscription(Odometry, est_topic, self.on_est, 50)
        self.pub_gt_path = self.create_publisher(Path, '/eval/ground_truth_path', 1)
        self.pub_est_path = self.create_publisher(Path, '/eval/estimate_path', 1)
        self.pub_err = self.create_publisher(Float64MultiArray, '/eval/error', 10)
        self.create_timer(float(self.get_parameter('report_period').value), self.report)
        self.get_logger().info(f'Evaluating {est_topic} (align={self.align})'
                               + (f', writing {csv_path}' if csv_path else ''))

    # ------------------------------------------------------------------ inputs
    def on_gt(self, msg):
        p = msg.pose.pose
        t = stamp_sec(msg)
        if self.gt_t and t <= self.gt_t[-1]:
            if t < self.gt_t[-1] - 1.0:      # simulation was reset
                self.gt_t, self.gt_pose = [], []
            else:
                return
        self.gt_t.append(t)
        self.gt_pose.append((p.position.x, p.position.y, yaw_of(p.orientation)))
        if len(self.gt_t) > 20000:          # keep ~400 s at 50 Hz
            del self.gt_t[:5000]
            del self.gt_pose[:5000]

    def gt_at(self, t):
        i = bisect.bisect_left(self.gt_t, t)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(self.gt_t):
                if best is None or abs(self.gt_t[j] - t) < abs(self.gt_t[best] - t):
                    best = j
        if best is None or abs(self.gt_t[best] - t) > self.max_dt:
            return None
        return self.gt_pose[best]

    def on_est(self, msg):
        t = stamp_sec(msg)
        gt = self.gt_at(t)
        if gt is None:
            return
        p = msg.pose.pose
        est = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.T_world_est is None:
            self.T_world_est = compose(gt, inverse(est)) if self.align else (0.0, 0.0, 0.0)
            self.frame = msg.header.frame_id or 'odom'
            self.gt_path.header.frame_id = self.est_path.header.frame_id = self.frame

        est_w = compose(self.T_world_est, est)
        pos_err = math.hypot(est_w[0] - gt[0], est_w[1] - gt[1])
        yaw_err = math.degrees(wrap(est_w[2] - gt[2]))
        if self.last_gt_xy is not None:
            self.distance += math.hypot(gt[0] - self.last_gt_xy[0], gt[1] - self.last_gt_xy[1])
        self.last_gt_xy = gt[:2]
        self.errors.append((t, pos_err, yaw_err))

        self.pub_err.publish(Float64MultiArray(data=[pos_err, yaw_err, self.distance]))
        if self.csv:
            self.csv.writerow([f'{t:.3f}', *(f'{v:.4f}' for v in gt), *(f'{v:.4f}' for v in est_w),
                               f'{pos_err:.4f}', f'{yaw_err:.3f}', f'{self.distance:.3f}'])

        # Paths drawn in the estimate's own frame so RViz can show both.
        if len(self.errors) % 5 == 0:
            gt_e = compose(inverse(self.T_world_est), gt)
            for path, pose in ((self.gt_path, gt_e), (self.est_path, est)):
                ps = PoseStamped()
                ps.header = msg.header
                ps.header.frame_id = self.frame
                ps.pose.position.x, ps.pose.position.y = pose[0], pose[1]
                ps.pose.orientation.z = math.sin(pose[2] / 2.0)
                ps.pose.orientation.w = math.cos(pose[2] / 2.0)
                path.poses.append(ps)
                path.header.stamp = msg.header.stamp
            self.pub_gt_path.publish(self.gt_path)
            self.pub_est_path.publish(self.est_path)

    # ----------------------------------------------------------------- report
    def summary(self):
        if not self.errors:
            return 'no matched samples yet (is the estimate publishing, with sim-time stamps?)'
        pe = [e[1] for e in self.errors]
        ye = [abs(e[2]) for e in self.errors]
        rmse = math.sqrt(sum(e * e for e in pe) / len(pe))
        drift = 100.0 * pe[-1] / self.distance if self.distance > 0.5 else float('nan')
        return (f'samples={len(pe)}  distance={self.distance:.2f} m  '
                f'ATE_rmse={rmse:.3f} m  max={max(pe):.3f} m  final={pe[-1]:.3f} m '
                f'({drift:.2f} % of distance)  yaw_final={self.errors[-1][2]:+.2f} deg  '
                f'yaw_max={max(ye):.2f} deg')

    def report(self):
        self.get_logger().info(self.summary())
        if self.csv:
            self.csv_file.flush()

    def close(self):
        if self.closed:
            return
        self.closed = True
        print('\n=== Trajectory evaluation ===\n' + self.summary().replace('  ', '\n'), flush=True)
        if self.csv:
            self.csv_file.close()


def main():
    rclpy.init()
    node = TrajectoryEvaluator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:   # Ctrl-C can invalidate the context mid-spin
        if rclpy.ok():
            raise
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
