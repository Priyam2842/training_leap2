# Localization Pipeline

This repository documents the URDF/Xacro sensor integration, Gazebo Harmonic simulation, ROS 2 Jazzy bridging, and localization pipeline for a 6-wheel rocker-bogie rover.

## 1. Completed Work

### 1.1 Sensor Integration & URDF/Xacro Configuration

All sensors are modeled in modular Xacro files, mounted flush to the rover chassis.

#### SICK picoScan150 (2D GPU LiDAR)

* **Gazebo Sensor Type:** `gpu_lidar`
* **Mounting Pose (`base_link` → `lidar_mount_link`):** `(x: 0.200 m, y: -0.105 m, z: 0.220 m)`, `pitch: 0.0 rad` (mounted flat on the front-right silver deck plate).
* **Optical Center (`lidar_mount_link` → `lidar_link`):** `z = 0.0628 m` (per SICK picoScan150 dimensional drawing, Fig. 56).
* **Parameters (Dynamic Sensing Profile 4 — Localization):**
  * **Update Rate:** `20 Hz`
  * **Field of View:** `276°` (`-2.4086 rad` to `+2.4086 rad`)
  * **Angular Resolution:** `0.25°` (`1105` horizontal samples, `1` vertical plane)
  * **Range:** `0.25 m` (min, raised from `0.05 m` blind zone to prevent chassis self-hits) to `25.0 m` (max), `0.001 m` resolution
  * **Range Noise:** Gaussian (`mean: 0.0`, `stddev: 0.016 m`)

#### Intel RealSense D435 / D435i (RGB-D Camera)

* **Gazebo Sensor Type:** `rgbd_camera` (aligned color and depth intrinsics by construction)
* **Mounting Pose (`base_link` → `camera_bottom_screw_frame`):** `(x: 0.276 m, y: 0.003 m, z: 0.254 m)`, `pitch: 15.0°` (`0.2618 rad` downward tilt).
* **Camera Link Offset (`camera_bottom_screw_frame` → `camera_link`):** `(x: 0.0125 m, y: 0.0 m, z: 0.0125 m)` (origin at front glass center for `25 × 90 × 25 mm` housing).
* **Optical Frames:** `camera_depth_optical_frame` and `camera_color_optical_frame` (`rpy: -π/2, 0, -π/2` — Z forward, X right, Y down).
* **Parameters (Datasheet Rev. 023, 16:9 HD Profile):**
  * **Resolution & Rate:** `848 × 480` @ `15 Hz` (`R8G8B8`)
  * **Horizontal FOV:** `87°` (`1.5184 rad`)
  * **Clip Planes:** Near `0.195 m` (Min-Z at `848×480`), Far `10.0 m`
  * **Depth Origin Offset:** `-0.0042 m` behind front cover glass
  * **Depth Noise:** Gaussian (`mean: 0.0`, `stddev: 0.005 m`)

#### Inertial Measurement Unit (IMU)

* **Frame:** `imu_link`
* **Noise Model:** Datasheet-derived Gaussian noise parameters (BMI088 / BMI085) for linear acceleration and angular velocity.

### 1.2 Gazebo-to-ROS 2 Bridge (`ros_gz_bridge`)

All sensor topics are bridged from Gazebo Harmonic to ROS 2 (`GZ_TO_ROS`) as follows:

| Sensor | Gazebo Topic | ROS 2 Topic | Gazebo Type | ROS 2 Message Type | Direction |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **IMU** | `/imu/data` | `/imu/data` | `gz.msgs.IMU` | `sensor_msgs/msg/Imu` | `GZ_TO_ROS` |
| **LiDAR Scan** | `/lidar/scan` | `/lidar/scan` | `gz.msgs.LaserScan` | `sensor_msgs/msg/LaserScan` | `GZ_TO_ROS` |
| **LiDAR Point Cloud** | `/lidar/scan/points` | `/lidar/scan/points` | `gz.msgs.PointCloudPacked` | `sensor_msgs/msg/PointCloud2` | `GZ_TO_ROS` |
| **Camera Info** | `/camera/camera_info` | `/camera/camera_info` | `gz.msgs.CameraInfo` | `sensor_msgs/msg/CameraInfo` | `GZ_TO_ROS` |
| **Camera Depth** | `/camera/depth_image` | `/camera/depth_image` | `gz.msgs.Image` | `sensor_msgs/msg/Image` | `GZ_TO_ROS` |
| **Camera RGB** | `/camera/image` | `/camera/image` | `gz.msgs.Image` | `sensor_msgs/msg/Image` | `GZ_TO_ROS` |
| **Camera Point Cloud** | `/camera/points` | `/camera/points` | `gz.msgs.PointCloudPacked` | `sensor_msgs/msg/PointCloud2` | `GZ_TO_ROS` |

### 1.3 TF Tree & Local Localization (Sensor Fusion)

* **TF Tree Validation:** Verified using `ros2 run tf2_tools view_frames` to confirm a single, unbroken transform tree:

  ```text
  odom
   └── base_footprint
        └── base_link
             ├── imu_link
             ├── lidar_mount_link ── lidar_link
             ├── camera_bottom_screw_frame ── camera_link
             │                                 ├── camera_color_optical_frame
             │                                 └── camera_depth_optical_frame
             ├── L_Rocker_Link / L_Boggie_Link ── (L_1, L_2, L_3 Wheels)
             └── R_Rocker_Link / R_Boggie_Link ── (R_1, R_2, R_3 Wheels)
  ```

* **Extended Kalman Filter (`robot_localization`):**
  * **Inputs:** Wheel odometry + `/imu/data`
  * **Outputs:** Filtered odometry on `/odometry/filtered` and the continuous `odom` → `base_footprint` TF transform.
  * **Status:** Local localization is active.


## EKF Generates Filtered Odometry (`/odometry/filtered`) (Local localization)

The `robot_localization` Extended Kalman Filter (`ekf_node`) fuses **wheel odometry** (`/odom`) and **IMU data** (`/imu/data`) to produce a continuous, smoothed estimate of the rover's 2D pose and motion on the `/odometry/filtered` topic (`nav_msgs/msg/Odometry`), while broadcasting the `odom` → `base_footprint` transform.

### Sensor Fusion Workflow
1. **Prediction Step:** The EKF uses an internal motion model (governed by `process_noise_covariance`, $Q$) to predict the rover's next state from its previous pose and velocity.
2. **Correction (Update) Step:** Incoming sensor measurements are weighted by their measurement noise covariances ($R$) and fused into the state estimate:
   - **Wheel Odometry** primarily drives forward linear velocity (`vx`).
   - **IMU** primarily corrects heading (`yaw`) and turning rate (`vyaw`), reducing drift caused by wheel slip during turns.
3. **Output:** The filter publishes the fused 2D pose (position and orientation) and twist (linear and angular velocities) to `/odometry/filtered`.

### Filtered Output Variables

| Variable | Meaning | Unit | Reference Frame |
| :--- | :--- | :--- | :--- |
| **`x`** | Forward/backward position from the starting point | meters (`m`) | `odom` |
| **`y`** | Left/right position from the starting point | meters (`m`) | `odom` |
| **`yaw_deg`** | Heading angle (rotation around the vertical Z-axis), converted from a quaternion | degrees (`deg`) | `odom` |
| **`vx`** | Forward/backward linear speed | `m/s` | `base_footprint` |
| **`vyaw`** | Turning rate (angular velocity around the Z-axis) | `rad/s` | `base_footprint` |

### Reference Frame 
- **Pose (`x`, `y`, `yaw_deg`):** Measured in the fixed **`odom`** frame (the rover's starting point and starting orientation).
- **Velocity (`vx`, `vyaw`):** Measured in the rover's own **`base_footprint`**


## EKF Tuning
[ekf_tuning_guide.md](ekf_tuning_guide.md)

## trajectory evaluation and tuning
[ekf_evaluation_and_tuning.md](ekf_evaluation_and_tuning.md)

## trajectory evaluation and tuning
[Lidar_odometry_ekf_fusion.md](Lidar_odometry_ekf_fusion.md)

## 2. Next Steps

### 2.1 Global Localization & Mapping (`slam_toolbox`)

Because the EKF only fuses relative motion (wheel encoders + IMU), its pose estimate drifts over time. The next milestone is adding global localization to complete the full `map` → `odom` → `base_footprint` transform chain:


### 2.2 Autonomous Navigation (`Nav2`) & 3D Obstacle Avoidance

