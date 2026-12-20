#!/usr/bin/env python3
"""2D Point-to-Point ICP LiDAR Odometry node for /lidar/scan -> /lidar/odom."""

import math
import numpy as np
from scipy.spatial import cKDTree

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import tf2_ros


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def icp_2d(src: np.ndarray, dst: np.ndarray, max_iter: int = 20,
           max_corr_dist: float = 0.5, tol: float = 1e-4):
    """Align 2D point cloud `src` (current) onto `dst` (previous).
    Returns (dx, dy, dyaw, mean_error, inlier_ratio).
    """
    tree = cKDTree(dst)
    R_total = np.eye(2)
    t_total = np.zeros(2)
    pts = src.copy()
    mean_err = float('inf')
    inlier_ratio = 0.0

    for _ in range(max_iter):
        dists, idxs = tree.query(pts, k=1)
        mask = dists < max_corr_dist
        if np.count_nonzero(mask) < 15:
            return 0.0, 0.0, 0.0, float('inf'), 0.0

        p = pts[mask]
        q = dst[idxs[mask]]
        inlier_ratio = len(p) / len(src)
        mean_err = float(np.mean(dists[mask]))

        # Closed-form 2D rigid alignment via SVD
        p_mean = p.mean(axis=0)
        q_mean = q.mean(axis=0)
        H = (p - p_mean).T @ (q - q_mean)
        U, _, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[-1, :] *= -1
            R = Vt.T @ U.T
        t = q_mean - R @ p_mean

        pts = (R @ pts.T).T + t
        R_total = R @ R_total
        t_total = R @ t_total + t

        if np.linalg.norm(t) < tol and abs(math.atan2(R[1, 0], R[0, 0])) < tol:
            break

    dyaw = math.atan2(R_total[1, 0], R_total[0, 0])
    return float(t_total[0]), float(t_total[1]), float(dyaw), mean_err, inlier_ratio


class LidarOdomICP(Node):

    def __init__(self):
        super().__init__('lidar_odom_icp_node')

        self.declare_parameter('scan_topic', '/lidar/scan')
        self.declare_parameter('odom_topic', '/lidar/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('min_range', 0.30)
        self.declare_parameter('max_range', 15.0)
        self.declare_parameter('subsample', 1)  # use every Nth ray for speed

        scan_topic = self.get_parameter('scan_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.min_range = float(self.get_parameter('min_range').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.subsample = int(self.get_parameter('subsample').value)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.lidar_offset = None  # (tx, ty) from base_footprint -> lidar_link

        self.prev_pts = None
        self.prev_stamp = None
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.sub = self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(Odometry, odom_topic, 10)
        self.get_logger().info(f'LidarOdomICP listening on {scan_topic}, publishing {odom_topic}')

    def _lookup_offset(self, scan_frame: str) -> bool:
        try:
            tf = self.tf_buffer.lookup_transform(
                self.base_frame, scan_frame, rclpy.time.Time(), timeout=Duration(seconds=0.2)
            )
            self.lidar_offset = (tf.transform.translation.x, tf.transform.translation.y)
            self.get_logger().info(
                f'Static offset {self.base_frame} -> {scan_frame}: '
                f'x={self.lidar_offset[0]:.3f}, y={self.lidar_offset[1]:.3f}'
            )
            return True
        except Exception as e:
            self.get_logger().warn(f'Waiting for TF {self.base_frame} -> {scan_frame}: {e}')
            return False

    def _scan_to_points(self, msg: LaserScan) -> np.ndarray:
        ranges = np.asarray(msg.ranges, dtype=np.float64)[::self.subsample]
        angles = msg.angle_min + np.arange(len(msg.ranges))[::self.subsample] * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges >= self.min_range) & (ranges <= self.max_range)
        r = ranges[valid]
        a = angles[valid]
        tx, ty = self.lidar_offset
        return np.column_stack((r * np.cos(a) + tx, r * np.sin(a) + ty))

    def on_scan(self, msg: LaserScan) -> None:
        if self.lidar_offset is None and not self._lookup_offset(msg.header.frame_id):
            return

        pts = self._scan_to_points(msg)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if len(pts) < 20:
            return

        if self.prev_pts is None:
            self.prev_pts = pts
            self.prev_stamp = stamp
            return

        dt = stamp - self.prev_stamp
        if dt <= 0.0:
            return

        dx, dy, dyaw, mean_err, inlier_ratio = icp_2d(pts, self.prev_pts)

        # Reject bad/degenerate scans (e.g., pitching into ground or open space)
        if not math.isfinite(mean_err) or mean_err > 0.15 or inlier_ratio < 0.4:
            self.prev_pts = pts
            self.prev_stamp = stamp
            return

        # Integrate pose in odom frame
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += c * dx - s * dy
        self.y += s * dx + c * dy
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))

        # Publish nav_msgs/Odometry
        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        # robot pose (x,y)
        #================================================================================================================
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y

        #================================================================================================================



        # robot heading (theta)
        #================================================================================================================
        # To publish the rover's heading, you have to convert yaw into those four quaternion values 
        # (for 2D motion, x and y stay 0.0, while z and w carry the yaw angle).
        '''
            odom.pose.pose.orientation is the robot's orientation (heading) in the odom frame, 
            just stored in quaternion format (x, y, z, w) instead of a single angle. 
            For your 2D node, it represents the robot's yaw angle relative to the direction it was facing when it started.
        '''
        # this is robots heading (theta) in 4 quantities
        qx, qy, qz, qw = yaw_to_quat(self.yaw)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        #================================================================================================================




        #================================================================================================================
        '''
            odom.pose.pose.position: (x,y)
            odom.pose.pose.orientation: theta (stored as qx,qy,qz,qw)
        '''
        #================================================================================================================




        # robots linear and angular velocities
        #================================================================================================================
        odom.twist.twist.linear.x = dx / dt
        odom.twist.twist.linear.y = dy / dt
        odom.twist.twist.angular.z = dyaw / dt
        #================================================================================================================

        
        # ======================================================================================
        # covarience
        # ======================================================================================
        # Scale covariance by ICP residual error
        pos_var = max(0.02, (mean_err * 2.0) ** 2)
        yaw_var = max(0.01, (mean_err * 1.5) ** 2)
        vel_var = max(0.05, pos_var / max(dt, 0.05))

        odom.pose.covariance[0] = pos_var
        odom.pose.covariance[7] = pos_var
        odom.pose.covariance[35] = yaw_var
        '''
            1. odom.pose.covarianceThe rows and columns follow the order: 
            [x, y, z, roll, pitch, yaw]
        '''
        odom.twist.covariance[0] = vel_var
        odom.twist.covariance[7] = vel_var
        odom.twist.covariance[35] = yaw_var / max(dt, 0.05)

        '''
            odom.twist.covariance:
            [vx, vy, vz, v_roll, v_pitch, v_yaw]
        '''


        
        self.pub.publish(odom)
        self.prev_pts = pts
        self.prev_stamp = stamp


def main(args=None):
    rclpy.init(args=args)
    node = LidarOdomICP()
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