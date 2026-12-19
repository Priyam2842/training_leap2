# EKF Tuning Guide (`robot_localization`)

This guide documents how to tune the `robot_localization` Extended Kalman Filter for local localization (`odom` $\rightarrow$ `base_footprint`).

Tuning the EKF comes down to three main levers:

1. **Sensor Fusion Parameters (`odom0_config`, `imu0_config`):** Decides which measurements enter the filter (`true`/`false` for each of the 15 states in `ekf.yaml`).
2. **Process Noise Covariance ($Q$):** The $15 \times 15$ diagonal matrix in `ekf.yaml` that controls **responsiveness vs. smoothness** (how much the EKF trusts its internal motion model vs. incoming sensors).
3. **Measurement Noise Covariance ($R$):** The covariance values published inside the `/wheel_odom` and `/imu/data` messages, which control **which sensor the EKF trusts more** when measurements disagree.

---

## EKF Equations, Dependencies & Sensor Data ($z_k$, $H_k$)

### Complete EKF Step-by-Step Equations & Dependencies

| Step / Term | Equation | Depends On | Role in the Filter |
| :--- | :--- | :--- | :--- |
| **1. Predicted Covariance ($P_k^-$)** | $P_k^- = F_{k-1} P_{k-1}^+ F_{k-1}^T + Q_{k-1}$ | **$Q$** | Adds process noise $Q$ directly to grow the predicted uncertainty of the motion model. |
| **2. Innovation Covariance ($S_k$)** | $S_k = H_k P_k^- H_k^T + R_k$ | **Both $Q$ and $R$** | Combines measurement noise $R_k$ directly with predicted uncertainty $P_k^-$ (from $Q$). |
| **3. Kalman Gain ($K_k$)** | $K_k = P_k^- H_k^T S_k^{-1}$ | **Both $Q$ and $R$** | Balances $P_k^-$ (numerator, from $Q$) against $S_k^{-1}$ (denominator, from $Q$ and $R$) to set sensor trust. |
| **4. State Update ($\hat{x}_k^+$)** | $\hat{x}_k^+ = \hat{x}_k^- + K_k \big(z_k - H_k \hat{x}_k^-\big)$ | **$Q$, $R$, $z_k$, $H_k$** | Computes the sensor error (**Innovation**: $z_k - H_k \hat{x}_k^-$) and scales it by $K_k$ to correct the predicted state. |
| **5. Updated Covariance ($P_k^+$)** | $P_k^+ = (I - K_k H_k) P_k^-$ | **Both $Q$ and $R$** | Reduces uncertainty after the sensor update, pulling in $Q$ via $P_k^-$ and both $Q$ and $R$ via $K_k$. |

### Sensor Data & Config ($z_k$ and $H_k$)

1. **$z_k$ — Measurement Vector (Actual Sensor Data)**
   $z_k$ holds the raw numbers arriving from a sensor topic at time step $k$. Its size changes depending on which sensor message just arrived:
   * When `/wheel_odom` arrives: $z_k = [v_x]$ (1 value, since only `vx` is `true` in `odom0_config`).
   * When `/imu/data_cov` arrives: $z_k = [v_{\text{roll}}, v_{\text{pitch}}, v_{\text{yaw}}]^T$ (3 values, since `vroll`, `vpitch`, and `vyaw` are `true` in `imu0_config`).

2. **$H_k$ — Measurement Matrix (Your `true`/`false` Config)**
   The EKF's predicted state $\hat{x}_k^-$ always has 15 variables, but a single sensor only measures a few of them. $H_k$ bridges that gap by extracting only the predicted states that correspond to $z_k$.
   In `robot_localization`, $H_k$ is built directly from `odom0_config` and `imu0_config`—putting a `1` where you wrote `true` and `0` everywhere else:

**How $z_k$ and $H_k$ Work Together**

In the state update equation:

$$
\hat{x}_k^+ = \hat{x}_k^- + K_k \underbrace{\big(z_k - H_k \hat{x}_k^-\big)}_{\text{Innovation (Error)}}
$$

---
## EKF parameters to tune
---
## 1. Sensor Fusion Parameters (`odom0_config` & `imu0_config`)

Every sensor configuration vector in `ekf.yaml` contains **15 boolean flags** corresponding to the EKF's internal state vector:

```yaml
# State order:
# [x,     y,     z,
#  roll,  pitch, yaw,
#  vx,    vy,    vz,
#  vroll, vpitch, vyaw,
#  ax,    ay,    az]
```

### Current Configuration (`ekf.yaml`)

```yaml
# Wheel odometry from /wheel_encoders -> /wheel_odom (nav_msgs/msg/Odometry)
odom0: /wheel_odom
odom0_config: [false, false, false,
               false, false, false,
               true,  false, false,
               false, false, false,
               false, false, false]
odom0_queue_size: 20

# 6-axis IMU (/imu/data) with orientation disabled -> fuse angular velocity
imu0: /imu/data
imu0_config: [false, false, false,
              false, false, false,
              false, false, false,
              true,  true,  true,
              false, false, false]
```

Currently using: **`Vx`** from odomety and **`Angular velocity: Vroll, Vpitch and Vyaw`** from IMU

---

## 2. Process Noise Covariance ($Q$)

`process_noise_covariance` ($Q$) is a $15 \times 15$ diagonal matrix in `ekf.yaml` representing how much uncertainty is added to the EKF's internal motion model at each prediction step:

$$
P_k^- = F_{k-1} P_{k-1}^+ F_{k-1}^T + Q_{k-1}
$$

### Matrix Configuration (`ekf.yaml`)

```yaml
# Process Noise Covariance (Q) - 15x15 diagonal matrix
# Diagonal order: [x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az]
process_noise_covariance: [
  0.05, 0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
  0.0,  0.05, 0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
  0.0,  0.0,  0.06, 0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
  0.0,  0.0,  0.0,  0.03, 0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
  0.0,  0.0,  0.0,  0.0,  0.03, 0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
  0.0,  0.0,  0.0,  0.0,  0.0,  0.06, 0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.025, 0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.025, 0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.04, 0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.01, 0.0,  0.0,  0.0,  0.0,  0.0,
  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.01, 0.0,  0.0,  0.0,  0.0,
  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.02, 0.0,  0.0,  0.0,
  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.01, 0.0,  0.0,
  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.01, 0.0,
  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.015
]
```

### How Tuning $Q$ Affects Behavior

Off-diagonal values remain `0.0`. Tuning is done by scaling the diagonal entries (most notably `x`, `y`, `yaw`, `vx`, and `vyaw`):

* **Increase $Q$ (e.g., $2\times$ to $5\times$):** The filter trusts its motion model *less* and reacts faster to incoming sensor readings.
* **Decrease $Q$ (e.g., $0.2\times$ to $0.5\times$):** The filter trusts its motion model *more* and produces a smoother trajectory.


Currently Process Noice Covarience not tunned

---

## 3. Measurement Noise Covariance ($R$)

Measurement Noise Covariance ($R$) is published **inside the sensor ROS 2 messages**, not in `ekf.yaml`. During the update step, the Kalman Gain compares $P$ against $R$:


* **Lower $R$:** Higher trust in that sensor measurement.
* **Higher $R$:** Lower trust in that sensor measurement.

### Wheel Odometry (`/wheel_odom`)

Set directly in the wheel odometry publisher's $6 \times 6$ row-major twist covariance array (`[vx, vy, vz, vroll, vpitch, vyaw]`):

```python
# Row-major 6x6 twist covariance: [vx, vy, vz, vroll, vpitch, vyaw]
cov = [0.0] * 36
cov[0] = vx_var          # Linear velocity X variance
cov[35] = self.vyaw_var  # Angular velocity Z variance
odom.twist.covariance = cov
```


### IMU (`/imu/data` $\rightarrow$ `/imu/data_cov`)


* **Node is Needed:** Gazebo's `gz.msgs.IMU` does not carry covariance fields, so `ros_gz_bridge` publishes all `0.0`s for `angular_velocity_covariance`. When `ekf_filter_node` receives `0.0`, it silently substitutes `1e-9`. To explicitly tune the IMU's $R$, insert a relay node between `ros_gz_bridge` and `ekf_filter_node` on a separate topic (never subscribe and publish on the same topic):



```text
ros_gz_bridge  ──(/imu/data)──▶  imu_cov_relay.py  ──(/imu/data_cov)──▶  ekf_filter_node
```

Currently the Mesurment Noice covareince R is not tuned so EKF.yaml directly takes data from /imu/data

#### `angular_velocity_covariance` State Order

In `sensor_msgs/msg/Imu`, `angular_velocity_covariance` is a **9-element row-major $3 \times 3$ matrix** ordered about `[vroll (x), vpitch (y), vyaw (z)]`:

```python
# State order: [vroll (x), vpitch (y), vyaw (z)]
# [vroll_cov,  0.0,         0.0,        # indices 0, 1, 2
#  0.0,        vpitch_cov,  0.0,        # indices 3, 4, 5
#  0.0,        0.0,         vyaw_cov]   # indices 6, 7, 8
```

After changin the Covarience value need to update the **`msg.angular_velocity_covariance`** and publish on the new topic /imu/data/cov.

Change the **`imu0: /imu/data`** to **`imu0: /imu/data_cov`** to take input the tuned parameters.

---

