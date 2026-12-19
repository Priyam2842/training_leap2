# EKF Evaluation and Tuning Workflow

 procedure for the `robot_localization` EKF (`/odometry/filtered`) against Gazebo ground truth using `trajectory_evaluator.py`.


### Step 1: Launch Simulation, Odometry, and EKF 

Launch your Gazebo world, ROS–Gazebo bridge, wheel odometry node (`/wheel_odom`) and `ekf_filter_node`.


### Step 2: Start the Trajectory Evaluator

Start `trajectory_evaluator.py` **before** the rover moves so it records the full trajectory from the origin. Remap `/odometry/wheel` to `/odometry/filtered` and enable simulation time:

```bash
ros2 run rover_tools trajectory_evaluator.py --ros-args \
  -r /odometry/wheel:=/odometry/filtered \
  -p use_sim_time:=true
```

### Step 3: Drive the Test Route

Run the automated route script so the rover drives the exact same repeatable path for every tuning run:

```bash
ros2 run rover_tools drive_route.py
```

### Step 4: Collect Results

Once the rover finishes the route, print the final summary (`ATE_rmse`, `max`, `final`, `yaw_final`, and `yaw_max`).

## 2. Evaluation Results (Run 1)

| Metric | Run 1 — Baseline | Meaning | 
| :--- | :--- | :--- | 
| **Samples** | `2221` | Matched pose samples evaluated | 
| **Distance** | `18.94 m` | Total ground-truth distance driven | 
| **ATE RMSE** | **`0.401 m`** | Average overall position error (~40 cm) | 
| **Max Error** | **`0.634 m`** | Worst single-point position error | 
| **Final Drift** | **`0.617 m (3.26%)`** | Position error at finish line | 
| **Yaw Final** | **`+0.50 deg`** | Heading error at finish line | 
| **Yaw Max** | **`0.73 deg`** | Worst heading error along the route | 

### Key Takeaways from Baseline Run 1

* **IMU (`vyaw`) is well-calibrated:** A maximum yaw error of `0.73 deg` and final yaw error of `+0.50 deg` over ~19 m confirms that `angular_velocity_covariance` (`1.197e-5`) and the EKF gyro fusion are working accurately.
* **Remaining `3.26%` drift is longitudinal (`vx`) / wheel slip:** With heading nearly exact, the `0.617 m` final position drift comes primarily from wheel slip and `/wheel_odom` `vx` scaling—normal for pure dead reckoning (encoders + IMU).

## 3. $Q$ and $R$ Tuning Log

* **High Yaw Error** $\rightarrow$ Adjust IMU $R$ (`vyaw` variance in `imu_cov_relay.py`) or `vyaw` in $Q$ (`ekf.yaml`).
* **Low Yaw Error, High Position Error** $\rightarrow$ Adjust Wheel Odom $R$ (`vx_var`) or `vx` in $Q$ (`process_noise_covariance` Row 7, Col 7 in `ekf.yaml`).
