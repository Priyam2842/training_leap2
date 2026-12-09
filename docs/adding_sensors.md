# Adding sensors to the rover

The rover ships with **wheel encoders only**. This page explains what goes
into adding a LiDAR, an Intel RealSense or an IMU in Gazebo
Harmonic. It covers the pieces and the pitfalls, not a copy-paste recipe. The
meshes you need are already in the repo.

## What you edit

| File | What goes there |
|---|---|
| `src/rover_description/urdf/sensors.xacro` | Sensor links, fixed joints to `base_link`, the `<gazebo><sensor>` blocks |
| `src/rover_gazebo/config/sensor_bridge.yaml` | Gazebo → ROS topic bridges for the new sensors (the launch file starts a second bridge automatically when this list is non-empty) |
| `src/rover_description/meshes/sensors/` | Already contains `realsense_d435.stl`, `sick_picoscan150.stl` and `lidar_generic.stl` (all in metres; origins and axes are described at the top of `sensors.xacro`) |

Nothing else needs changing. The MarsYard and flat worlds already load the
`Sensors` (rendering, ogre2), `Imu`, `Magnetometer` and `AirPressure`
systems. There is **no GNSS**: the yard is GNSS-denied, as at ERC, so the
worlds have no NavSat system and no geodetic origin.

With `colcon build --symlink-install`, a relaunch picks up xacro and YAML edits.

## The pattern every sensor follows

1. **Link + fixed joint.** A link for the sensor body (visual = the mesh,
   collision = a simple box or cylinder, small inertial), attached to
   `base_link` with a fixed joint at the mount pose. Gazebo merges fixed links
   into their parent, so this costs nothing in physics.
2. **`<gazebo reference="sensor_link">` with a `<sensor>`.** Set `type`,
   `update_rate`, a `<topic>`, a noise model, and
   **`<gz_frame_id>`**, which becomes `header.frame_id` in ROS. If it is
   wrong, nothing lines up in RViz.
3. **Bridge entry.** Map each Gazebo topic to a ROS topic and message type in
   `sensor_bridge.yaml`.
4. **Verify.** `gz topic -l` (does Gazebo publish it?), `ros2 topic hz`
   (does it reach ROS?), then RViz with Fixed Frame `base_link`: does the data
   appear where the sensor physically sits, pointing the right way?

Useful bridge type pairs:

| ROS type | Gazebo type |
|---|---|
| `sensor_msgs/msg/LaserScan` | `gz.msgs.LaserScan` |
| `sensor_msgs/msg/PointCloud2` | `gz.msgs.PointCloudPacked` |
| `sensor_msgs/msg/Image` | `gz.msgs.Image` |
| `sensor_msgs/msg/CameraInfo` | `gz.msgs.CameraInfo` |
| `sensor_msgs/msg/Imu` | `gz.msgs.IMU` |

References: Gazebo sensors tutorial <https://gazebosim.org/docs/harmonic/sensors>,
SDF `<sensor>` spec <http://sdformat.org/spec?ver=1.10&elem=sensor>,
`ros_gz_bridge` README (full type table).

---

## LiDAR

**Sensor type:** `gpu_lidar`. It renders on the GPU, which is fast. It publishes
a `LaserScan` on `<topic>` and a packed point cloud on `<topic>/points`.

**Configuring it** (`<lidar><scan>` and `<range>`):
* `horizontal`: `samples`, `min_angle`, `max_angle`. A 360° LiDAR uses ±π.
  The SICK picoScan150 is a single-plane scanner with a 276° field of view, so
  it uses ±2.41 rad.
* `vertical`: set `samples` > 1 for a 3D LiDAR, e.g. 16 beams over ±15° for a
  VLP-16-class sensor. For a 2D scanner leave one sample.
* `range`: `min` (keep it above the distance to the rover's own body), `max`,
  `resolution`.
* `noise`: Gaussian on range, typically 1–3 cm.
* `update_rate`: 10–20 Hz. Take resolution and range from the datasheet of the
  unit you actually have.

**Mounting ideas:**
* **Mast top**: the chassis mast plate is about 0.68–0.74 m above `base_link`
  (x ≈ −0.64…−0.09 m). It gives the best all-round view, but the chassis
  occludes the ground close to the rover. A slight forward pitch (5–15°) puts
  more beams on the terrain ahead.
* **Front deck** (about 0.36 m above `base_link`, x ≈ 0.26 m): good near-field
  ground coverage, but the mast blocks the rear.
* Check self-hits: in RViz, any points on the rover body mean you should
  raise `range/min` or crop them in software.
* The `sick_picoscan150.stl` origin is the centre of its mounting base with +Z
  up, so the scan plane sits a few centimetres above the link origin. Put the
  sensor frame at the optical centre (a second link or an origin offset), not
  at the mounting base. `lidar_generic.stl` has its cylinder axis along mesh Y;
  rotate the *visual* to stand it up, and keep the sensor frame's X forward
  and Z up.

**Frames:** LiDAR data uses the normal body convention (x forward, z up), not
the optical one.

---

## Intel RealSense D435 / D435i

**Sensor type:** either
* one `rgbd_camera`, which gives colour, depth, a point cloud and camera info
  from a single sensor with identical intrinsics, so depth and colour are
  aligned by construction; or
* a `camera` + `depth_camera` pair, which lets you give them different
  resolutions and rates (the real D435's RGB and depth FOVs differ).

With `<topic>camera</topic>`, an `rgbd_camera` publishes `camera/image`,
`camera/depth_image`, `camera/points` and `camera/camera_info`. Bridge them to
names that match the real RealSense driver (`/camera/color/image_raw`,
`/camera/aligned_depth_to_color/image_raw`, `/camera/depth/color/points`,
`/camera/color/camera_info`). Then the same code runs on the real rover.

**Configuring it, from the D435 datasheet:**
* `horizontal_fov`: depth about 87° (1.52 rad), RGB about 69° (1.20 rad).
  For a single `rgbd_camera` choose one; the depth FOV is usually more useful
  for obstacles.
* Image: 640×480 or 848×480 at 15–30 Hz. Higher costs GPU time for every render.
* `clip`: near about 0.2–0.3 m, far about 10 m. Depth is only trustworthy
  to about 4–5 m, see `knowledge_base.md` §7.2.
* Noise: a few mm of Gaussian depth noise is the simple model. A more honest
  model grows with z², which Gazebo does not do natively. Add it in a small
  ROS node if you need it.

**Mounting:**
* On the real Aries rover the D435 sits on the front of the chassis with its
  bottom screw mount at about **(0.276, 0.003, 0.254) m from `base_link`**,
  looking forward. Tilt it down 10–25° if the goal is terrain just ahead.
* `realsense_d435.stl` has its origin at the centre of the front glass with
  +X out of the lens, and the housing extends 25 mm behind (−X).

**Frames: get the optical frame right.**
* The real driver publishes `camera_link` (x forward) and
  `camera_color_optical_frame` / `camera_depth_optical_frame` (z forward,
  x right, y down; rotation rpy = (−π/2, 0, −π/2) from the link).
* Images and depth must be stamped in the **optical** frame (`gz_frame_id`).
  If the cloud appears standing upright or pointing at the sky in RViz, this is why.

**Alternative:** `ros-jazzy-realsense2-description` provides the official
`_d435.urdf.xacro` macro with all the real frames (infra1/2, colour, depth,
IMU on the D435i). You can include it instead of building links by hand. You
then add the Gazebo `<sensor>` blocks yourself, and the repo gains an apt
dependency.

---

## IMU

* Type `imu`, 100–200 Hz, on a link near the chassis centre.
* Set **`<enable_orientation>false</enable_orientation>`**. Gazebo's
  orientation output is exact (ground truth), and a real 6-axis IMU does not
  provide one.
* Noise per axis for `angular_velocity` and `linear_acceleration`:
  `stddev`, `bias_mean`, `bias_stddev`. Derive them from a real datasheet
  (noise density × √rate). Verify with an Allan deviation plot from a
  stationary log.

---

## Performance notes

* Every camera, depth or `gpu_lidar` sensor is a render pass. The MarsYard
  runs close to real time with encoders only. Each render sensor at high
  resolution and rate pulls the real-time factor down. Start low (640×480 at
  15 Hz, 16×1024 LiDAR at 10 Hz).
* Render sensors need an OpenGL 3.3 context. On a desktop, `headless:=true`
  (no GUI window) still renders through the desktop's display. On a machine
  with **no display**, add `headless_rendering:=true` (EGL). If Gazebo then
  logs `eglInitialize failed` / `OpenGL 3.3 is not supported`, that GPU driver
  has no usable EGL. Run with a display, or a virtual one (`xvfb-run`).
* Tested setup: a `gpu_lidar` with `<topic>lidar</topic>` publishes `/lidar` +
  `/lidar/points`, and an `rgbd_camera` with `<topic>camera</topic>` publishes
  `/camera/image`, `/camera/depth_image`, `/camera/points` and
  `/camera/camera_info`. With both on the MarsYard, the real-time factor was
  about 0.85 on a laptop GPU.
* Bridging large images and clouds into ROS costs CPU on both sides. Bridge
  only the topics you consume.
