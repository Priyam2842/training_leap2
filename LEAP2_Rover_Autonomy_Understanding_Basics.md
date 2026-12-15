
# LEAP2 Rover Autonomy – My Understanding

## 1. How the Complete System Works

My understanding is that rover autonomy is a chain of connected parts. The sensors collect information about the rover and its surroundings. Odometry and localization estimate where the rover is and how it is moving. Perception makes sense of the camera and LiDAR data, and mapping stores what the rover has learned about the terrain.

The navigation system then chooses a route, while the controller turns that route into movement commands.

**Overall pipeline:**

`Sensors → Odometry → Localization → Perception → Mapping → Planning → Control`

## 2. Sensors and Odometry

The rover uses different sensors because each one has strengths and limitations:

- **Wheel Encoders:** Measure wheel rotation and help estimate distance, but wheel slip can make the estimate inaccurate.
- **IMU:** Uses a gyroscope and accelerometer to measure turning rate and motion. Gyroscope bias can cause heading drift.
- **Camera / RealSense:** Provides visual information. A depth camera can also estimate how far objects are from the rover.
- **LiDAR:** Measures distances to surrounding objects and can produce a 3D point cloud.

## 3. Localization and Sensor Fusion

Localization estimates the rover's position and heading (its pose).

In ROS, the main coordinate frames are `map`, `odom` and `base_link`:

- **map:** The global reference frame.
- **odom:** Gives smooth local movement but can drift over time.
- **base_link:** Is attached to the rover body.

Since no sensor is perfect, the system combines measurements.

An **Extended Kalman Filter (EKF)** is commonly used to combine wheel odometry and IMU data. It first predicts the rover's next state and then corrects that prediction using sensor measurements.

**Covariance** represents how uncertain an estimate is.

Other methods covered in the training include:

- Complementary Filters
- Unscented Kalman Filter (UKF)
- Particle Filters
- Factor Graphs

For global corrections, the rover can use known landmarks such as **ArUco markers** or match its sensor data against a map.

**SLAM (Simultaneous Localization and Mapping)** is used when the rover needs to build a map while also estimating its own position.

Recognising a place visited earlier is called **loop closure**, which can help reduce accumulated drift.

## 4. Perception and Mapping

Perception is how the rover understands what is around it.

A LiDAR point cloud contains many 3D points. Before using it, the system can process the data through several steps:

1. **Deskew:** Corrects motion distortion in the point cloud.
2. **Filtering:** Removes points outside the useful area.
3. **Voxel Filtering:** Reduces the number of points.
4. **Outlier Removal:** Removes noisy points.

The next step is to separate the ground from objects and group the remaining points.

Some important techniques are:

- **RANSAC:** Fits a ground plane while ignoring outliers.
- **DBSCAN:** Groups nearby points into clusters, which can represent rocks or other obstacles.
- **ICP and NDT:** Align point clouds, for example when matching one scan with another.

The processed information can be stored in different types of maps:

- **Occupancy Map:** Shows which areas may be blocked.
- **Elevation Map:** Stores terrain height.
- **Traversability Map:** Estimates how safe or difficult an area is to drive over.

For a rover on uneven ground, slope, roughness and step height matter—not just whether an obstacle is present.

## 5. Navigation and Control

Once the rover has a position estimate and a map, navigation works out how to reach a goal.

Navigation generally involves two levels:

### Global Planning

A global planner finds a route across the map.

Examples:
- A*
- Dijkstra
- D* Lite

### Local Planning

A local planner reacts to nearby obstacles and chooses short-term movement.

Examples:
- Dynamic Window Approach (DWA)
- Pure Pursuit
- Model Predictive Control (MPC)

### Control and ROS 2 Nav2

The controller produces movement commands, commonly linear and angular velocity commands.

**Nav2** brings together maps and costmaps, planners, controllers and recovery behaviours in ROS 2.

For rough terrain, the planner should consider traversability costs as well as obstacles. The rover should also slow down on steep or rough areas.

## 6. What I Took Away from the Training

The main thing I understood is that autonomous navigation does not depend on one sensor or one algorithm.

Each part supports the next one:

- Sensors provide measurements.
- Estimation works out the rover's state.
- Perception understands the environment.
- Mapping organises that information.
- Planning selects a route.
- Control makes the rover move.

Correct timestamps and coordinate frames are important throughout the system. If one part gives incorrect information, it can affect the whole navigation pipeline.

Overall, I understood how these different components work together to make autonomous rover navigation possible.
