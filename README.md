# training_leap2

Knowledge-transfer workspace for rover **localization, sensor fusion,
perception and navigation**.

It contains two things:

1. **A simulator**: the Aries six-wheel rocker-bogie rover in a
   survey-accurate Gazebo model of the **ERC 2026 MarsYard**. The rover has
   **wheel encoders only**, so you can build a stack up from nothing and add
   sensors as you need them. Like the ERC competition, the yard is
   **GNSS-denied**: absolute position has to come from landmarks or map matching.
2. **Documentation**: what the team knows about how these systems work and
   how to approach implementing them.

| Doc | What's in it |
|---|---|
| [docs/knowledge_base.md](docs/knowledge_base.md) | Frames and uncertainty, sensors and their errors, odometry, sensor fusion (complementary, KF, **EKF, UKF**, ESKF, particle filter, factor graphs), localization and SLAM, **perception** (LiDAR pipeline, **Intel RealSense**, **RANSAC, DBSCAN**, ICP, NDT, maps), **navigation** (global and local planners, path-planning algorithms and implementation ideas) |
| [docs/adding_sensors.md](docs/adding_sensors.md) | How to add a **LiDAR**, **RealSense** or IMU to the simulated rover: what each needs, mounting, frames, pitfalls |
| [docs/robot_reference.md](docs/robot_reference.md) | Rover dimensions, topics, TF frames, MarsYard coordinates, handy commands |

---

## Requirements

Ubuntu 24.04 · **ROS 2 Jazzy** · **Gazebo Harmonic**

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
     ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui \
     ros-jazzy-teleop-twist-keyboard python3-yaml python3-matplotlib
# or, from the workspace root:
rosdep install --from-paths src --ignore-src -y
```

Optional, for experimenting: `ros-jazzy-robot-localization`,
`ros-jazzy-navigation2`, `ros-jazzy-slam-toolbox`,
`ros-jazzy-realsense2-description`, `python3-opencv`, `open3d` (pip).

## Build and run

```bash
cd ~/training_leap2
colcon build --symlink-install
source install/setup.bash

ros2 launch rover_gazebo sim.launch.py                   # MarsYard, start S1, Gazebo + RViz
ros2 run teleop_twist_keyboard teleop_twist_keyboard     # drive (i = forward, k = stop)
```

| Launch argument | Default | |
|---|---|---|
| `world` | `marsyard` | `marsyard` or `flat` (flat plane for debugging) |
| `start` | `S1` | MarsYard start `S1`…`S9`, or `custom` with `x`, `y`, `z`, `yaw` |
| `yaw` | face yard centre | Initial heading [rad] |
| `headless` | `false` | Gazebo server only, no GUI window |
| `headless_rendering` | `false` | Render camera/LiDAR via EGL on machines with **no display** (servers, containers). Some GPU drivers don't support it. |
| `rviz` | `true` | |

> On start-up Gazebo logs `Attempting to create a mimic constraint for joint
> [R_Rocker_Joint] … not supported`. This is expected: the rocker differential
> is enforced by `rocker_differential.py` instead.
>
> The Gazebo diff-drive plugin keeps executing the **last** `/cmd_vel`. If the
> node publishing it dies, the rover keeps going. Publish a zero Twist to stop it.

## What the rover gives you

| Topic | |
|---|---|
| `/wheel_encoders` | `sensor_msgs/JointState`, 6 wheels, 4096 ticks/rev, 50 Hz. The only sensor. |
| `/cmd_vel` | `geometry_msgs/Twist` command |
| `/tf_static`, `/joint_states` | Robot model |
| `/ground_truth/odom` | Exact pose in the MarsYard frame, **for evaluation only** |

Nothing publishes `odom → base_footprint` until you run an odometry or
estimation node. Wheels slip on the simulated soil, so encoder odometry
drifts realistically, which is why you need other sensors.

**Ground truth is for evaluation only.** Use it to measure and plot how good
an estimate is, and as a lab-style reference for calibration. Never feed it
into an estimator, planner or controller, because the real rover has no such
topic.

## Workspace layout

```
src/
├── rover_description/      Rover URDF + all meshes
│   ├── urdf/sensors.xacro          ← sensor mount point (empty)
│   └── meshes/sensors/             ← RealSense D435, SICK picoScan150, generic LiDAR meshes
├── rover_gazebo/           MarsYard + flat worlds, terrain assets, launch, bridges,
│   │                       wheel-encoder simulator, rocker differential
│   └── config/sensor_bridge.yaml   ← bridges for sensors you add
└── rover_tools/            Evaluation and repeatable test drives
docs/                       Knowledge base, sensor guide, robot reference
```

The repo is self-contained: rover meshes, terrain heightmap and texture,
landmark textures and sensor meshes are all included. No external model
downloads are needed.

## Tools for experiments (`rover_tools`)

| Command | Purpose |
|---|---|
| `ros2 run rover_tools trajectory_evaluator.py --ros-args -p use_sim_time:=true -p estimate_topic:=/your/odom -p output_csv:=run.csv` | Compares any `nav_msgs/Odometry` estimate with ground truth: ATE RMSE, final error, drift %, heading error. Publishes overlay paths for RViz. |
| `ros2 run rover_tools drive_route.py` | Drives a repeatable, traversable route on the MarsYard (start `S1`): `route:=benchmark` or `benchmark_return`, or a custom `waypoints` list. It steers on ground truth because it is only a test harness, so every estimator sees the same motion. |
| `ros2 run rover_tools drive_pattern.py --ros-args -p pattern:=square` | Open-loop patterns (`straight`, `square`, `figure8`, `slalom`, `spin`) for the **flat** world |
| `ros2 run rover_tools plot_trajectory.py run1.csv run2.csv -o out.png` | Plots one or more evaluator runs |
| `rover_tools/config/marsyard_map.yaml` | Coordinates of starts S1–S9, waypoints W1–W9, P1, and the 15 ArUco landmarks |

Reference numbers from a basic wheel-odometry node:

| Run | Wheel separation | Final error | Final heading error |
|---|---|---|---|
| Flat world, `square` | geometric (0.759 m) | 10 % of distance | 32° |
| Flat world, `square` | calibrated (~0.83 m) | 0.5 % | 2.7° |
| MarsYard, `benchmark_return` (30 m) | calibrated | 22 % | 30° |

The difference between the first two rows is skid-steer scrubbing (see the
knowledge base, §3). The MarsYard row is slopes, pivots in place and lateral
slip, which is what sensor fusion has to fix.
