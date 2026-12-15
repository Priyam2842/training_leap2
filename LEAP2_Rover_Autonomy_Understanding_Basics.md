**LEAP2 Understanding**
**1. How the complete system works:**
My understanding is that rover autonomy is a chain of connected parts. The sensors collect information about the rover and its surroundings. Odometry and localization estimate where the rover is and how it is moving. Perception makes sense of the camera and LiDAR data, and mapping stores what the rover has learned about the terrain. The navigation system then chooses a route, while the controller turns that route into movement commands.
**2. Sensors and odometry:**
The rover uses different sensors because each one has strengths and limitations:
Wheel encoders measure wheel rotation and help estimate distance, but wheel slip can make the estimate inaccurate.
IMU uses a gyroscope and accelerometer to measure turning rate and motion. Gyroscope bias can cause heading drift.
Camera / RealSense provides visual information; a depth camera can also estimate how far objects are from the rover.
LiDAR measures distances to surrounding objects and can produce a 3D point cloud.
**3. Localization and sensor fusion:**
Localization estimates the rover's position and heading (its pose). In ROS, the main frames are map, odom and base_link. The map frame is the global reference, odom gives smooth local movement but can drift, and base_link is attached to the rover body.
Since no sensor is perfect, the system combines measurements. An EKF is commonly used to combine wheel odometry and IMU data: it first predicts the rover's next state, then corrects that prediction using sensor measurements. Covariance represents how uncertain an estimate is. Other methods in the training include complementary filters, UKF, particle filters and factor graphs.
For global corrections, the rover can use known landmarks such as ArUco markers or match its sensor data against a map. SLAM is used when the rover needs to build a map while also estimating its own position. Recognising a place visited earlier is called loop closure and can help reduce accumulated drift.
**4. Perception and mapping:**
Perception is how the rover understands what is around it. A LiDAR point cloud contains many 3D points. Before using it, the system can correct motion distortion (deskew), remove points outside the useful area, reduce the number of points with voxel filtering, and remove noisy outliers.
The next step is to separate the ground from objects and group the remaining points. RANSAC can fit a ground plane while ignoring outliers. DBSCAN groups nearby points into clusters, which can represent rocks or other obstacles. ICP and NDT are used to align point clouds, for example when matching one scan with another.
The processed information can be stored in different maps. An occupancy map shows which areas may be blocked. An elevation map stores terrain height, and a traversability map estimates how safe or difficult an area is to drive over. For a rover on uneven ground, slope, roughness and step height matter—not just whether an obstacle is present.
**5. Navigation and control:**
Once the rover has a position estimate and a map, navigation works out how to reach a goal. A global planner finds a route across the map; examples include A*, Dijkstra and D* Lite. A local planner reacts to nearby obstacles and chooses short-term movement. Examples include DWA, Pure Pursuit and MPC.
The controller produces movement commands, commonly linear and angular velocity commands. Nav2 brings together maps and costmaps, planners, controllers and recovery behaviours in ROS 2. For rough terrain, the planner should consider traversability costs as well as obstacles. The rover should also slow down on steep or rough areas.
**6. What I took away from the training:**
The main thing I understood is that autonomous navigation does not depend on one sensor or one algorithm. Each part supports the next one: sensors provide measurements, estimation works out the rover's state, perception understands the environment, mapping organises that information, planning selects a route and control makes the rover move. Correct timestamps and coordinate frames are important throughout the system. If one part gives incorrect information, it can affect the whole navigation pipeline.
