# 2D LiDAR Odometry & EKF Fusion (`lidar_odom_icp.py`)

This document explains how raw 2D LiDAR data from the SICK picoScan150 (`/lidar/scan`) is converted into robot odometry (`/lidar/odom`) using **2D Iterative Closest Point (ICP)** and fused into the local `robot_localization` EKF (`odom` $\rightarrow$ `base_footprint`).

## 1. Why Need `lidar_odom_icp.py`

* **The EKF cannot fuse raw laser scans directly:** `robot_localization` only accepts pose, twist, or acceleration messages ekf cant fuse raw data coming from `/lidar/scan` topic.
* **Why add LiDAR to Wheel + IMU:** Wheel encoders measure *wheel rotation*, not *ground motion*. On the MarsYard's granular soil and slopes, longitudinal wheel slip leaves ~3.26% drift even after fusing the IMU gyroscope. LiDAR measures how surrounding rocks, ridges, and posts move past the rover, making it immune to wheel slip.

## 2. System Architecture

```text
/lidar/scan (LaserScan) ──► lidar_odom_icp.py ──► /lidar/odom (Odometry)
                                                        │
/wheel_odom (vx) ───────────────────────────────────────┼──► ekf_filter_node ──► odom → base_footprint
/imu/data (vyaw) ───────────────────────────────────────┘
```

> `lidar_odom_icp.py` publishes `/lidar/odom` **without** broadcasting a TF transform. The local EKF remains the single broadcaster of `odom` $\rightarrow$ `base_footprint`.

## 3. Step-by-Step Data Workflow

1. **Raw scan $(r, \theta)$:** Distance to surrounding objects at each laser angle. data subscribed from topic `/lidar/scan`
2. **Object points $(x_{\text{obj}}, y_{\text{obj}})$:** Polar-to-Cartesian conversion in the robot's frame (`base_footprint`).
3. **ICP scan matching $(dx, dy, d\text{yaw})$:** Compares the current scan's object points to the previous scan's object points to calculate how much the rover moved between frames.
4. **Robot pose $(x, y, \text{yaw})$ in `odom`:** Accumulates those $(dx, dy, d\text{yaw})$ steps from the starting point $(0, 0, 0)$ and publishes `/lidar/odom` (with covariance) so the EKF can fuse it.

## 4. Fusing `/lidar/odom` into the Local EKF (`config/ekf.yaml`)

In `ekf.yaml`, `/lidar/odom` is added as `odom1` alongside `odom0` (`/wheel_odom`) and `imu0` (`/imu/data`):

```yaml
    # LiDAR ICP odometry (direct vx)
    odom1: /lidar/odom
    odom1_config: [false, false, false,   # 
                   false, false, false,   # roll, pitch, yaw (IMU handles yaw)
                   true,  false, false,   # vx, vy, vz
                   false, false, false,   # vroll, vpitch, vyaw
                   false, false, false]   # ax, ay, az
    odom1_differential: false
    odom1_relative: false
    odom1_queue_size: 10
    odom1_pose_rejection_threshold: 5.0
```

## 5. Final Trajectory Evaluation Result

Evaluated using `trajectory_evaluator.py` on `/odometry/filtered` in the MarsYard Gazebo environment:

```text
=== Trajectory evaluation ===
samples=2563
distance=22.76 m
ATE_rmse=0.383 m
max=0.640 m
final=0.605 m (2.66 % of distance)
yaw_final=-0.40 deg
yaw_max=1.41 deg
```

**Summary:** Fusing direct $v_x$ from `/lidar/odom` improved final position drift from the **3.26%** Wheel + IMU baseline down to **2.66%** (`0.383 m` ATE RMSE) while maintaining sub-degree heading accuracy (`-0.40°` final yaw error).