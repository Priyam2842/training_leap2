# LEAP2 Knowledge Base: Localization, Perception & Navigation

This document passes on what the team knows about building a rover autonomy
stack: what each technique is, why it exists, where it breaks, and **how you
would go about implementing it**. Sections give ideas and structure rather
than step-by-step recipes. The simulator in this repo (`README.md`) is where
you try them.

**Contents**

1. [The stack at a glance](#1-the-stack-at-a-glance)
2. [Foundations: frames, time, uncertainty](#2-foundations-frames-time-uncertainty)
3. [Sensors and their errors](#3-sensors-and-their-errors)
4. [Odometry](#4-odometry)
5. [Sensor fusion and filters](#5-sensor-fusion-and-filters): complementary, KF, EKF, UKF, ESKF, information filter, particle filter, factor graphs
6. [Localization and SLAM](#6-localization-and-slam)
7. [Perception](#7-perception): LiDAR pipeline, Intel RealSense, RANSAC, DBSCAN, ICP, NDT, maps
8. [Navigation](#8-navigation): global planners, local planners and controllers
9. [Things to build in this simulator](#9-things-to-build-in-this-simulator)
10. [Further reading](#10-further-reading)

---

## 1. The stack at a glance

```
 Sensors                Estimation                  World model            Decision & control
 ───────                ──────────                  ───────────            ──────────────────
 wheel encoders ─┐
 IMU ────────────┼─► odometry ─► local filter (EKF) ──► odom→base_footprint
 camera ─────────┼─► landmark/VO ─────┤
 RealSense ──────┼─► point cloud ─┐   ▼
 LiDAR ──────────┘                ├─► global localization ─► map→odom
                                  │
                                  └─► mapping ─► elevation / occupancy / costmap
                                                        │
                                       goal ─► global planner ─► path ─► local planner / controller ─► /cmd_vel
```

Keep three questions apart:

* **Where am I?** This is localization. There are two flavours: *local*
  (smooth, drifts slowly) and *global* (absolute, may jump).
* **What is around me?** This is perception and mapping.
* **How do I get there?** This is planning and control.

Most debugging time is lost when a problem in one layer is blamed on another.
A controller "oscillating" is often a localization estimate jumping. A
planner "refusing to plan" is often a costmap built in the wrong frame.

---

## 2. Foundations: frames, time, uncertainty

### 2.1 Coordinate frames (REP-103 / REP-105)
* Robot body: **x forward, y left, z up**. World: **ENU** (east, north, up).
* Camera **optical** frames are different: z forward, x right, y down. Every
  camera driver publishes both `*_link` and `*_optical_frame`, and getting
  this rotation wrong is a classic bug.
* The standard tree is `map → odom → base_link (base_footprint) → sensors`.
  * `odom → base`: continuous and smooth, but drifts. Published by the local
    estimator. Good for control and local obstacle avoidance.
  * `map → odom`: the correction that makes the pose globally right. It may
    jump. Published by the global localizer, which computes it as
    `map→base ∘ (odom→base)⁻¹`.
  * Each frame has **exactly one** parent and one publisher. Two nodes
    publishing `odom → base` is the most common TF bug.
* Static sensor mounts come from the URDF via `robot_state_publisher`. Never
  hard-code mount offsets inside algorithm code.

### 2.2 Time
* Every measurement carries a stamp. Fuse measurements **at their stamp**,
  not at arrival time.
* In simulation run every node with `use_sim_time: true`.
* Sensors have latency (a camera at 100 ms is common). A filter that ignores it
  will be overconfident during fast turns. Options: buffer the state history
  and re-apply measurements late, or predict the measurement back to its stamp.

### 2.3 Uncertainty
* Represent estimates as a **mean and covariance**. A pose without
  covariance cannot be fused.
* Gaussian errors are the default assumption. Real errors are often biased
  (calibration), heavy-tailed (outliers, wrong data association) or correlated in time
  (slip, drift). Filters assume white noise, so model the bias explicitly or
  inflate the covariance.
* **Bayes filter**: every filter below is an approximation of it.
  * *predict*: bel⁻(xₜ) = ∫ p(xₜ | uₜ, xₜ₋₁) bel(xₜ₋₁) dxₜ₋₁
  * *update*: bel(xₜ) = η · p(zₜ | xₜ) · bel⁻(xₜ)

  The motion model p(x | u, x′) and the measurement model p(z | x) are where
  all the engineering goes.

---

## 3. Sensors and their errors

| Sensor | Measures | Good at | Typical failures |
|---|---|---|---|
| **Wheel encoders** | wheel rotation | short-term distance, high rate, cheap | slip, skid-steer scrubbing, sinkage, wheel-radius error |
| **IMU (gyro + accel)** | angular rate, specific force | short-term heading, attitude (roll/pitch from gravity) | gyro bias drift, vibration, accel ≠ gravity while accelerating |
| **Magnetometer** | magnetic field | absolute heading | motors and steel nearby, needs hard/soft-iron calibration |
| **Camera** | bearing to features | landmarks (ArUco), visual odometry | lighting, motion blur, textureless ground, scale ambiguity (mono) |
| **RGB-D / stereo (RealSense)** | dense depth + colour | obstacles 0.3–5 m, terrain shape near the rover | error ∝ distance², sunlight, reflective/dark surfaces, narrow FOV |
| **LiDAR** | ranges, 2D or 3D | accurate geometry to tens of metres, lighting-independent | sparse vertically, dust, cost, motion distortion while moving |

Things worth knowing:

* **Encoders** measure the *wheel*, not the *ground*. A skid-steer rover (like
  this one) scrubs sideways in every turn, so its **effective track width**
  for odometry is larger than the geometric one. In this sim it is about 9 %
  larger, and it changes with terrain. Calibrate it (UMBmark-style squares,
  or spin in place against a reference).
* **IMU noise** is specified as *noise density* (°/s/√Hz → angle random walk)
  and *bias instability* (°/h). Discrete noise per sample is
  σ = density · √(sample rate). Characterise a real IMU with an **Allan
  deviation** plot from a long stationary log.
* **No GNSS.** The ERC MarsYard (and Mars) is GNSS-denied. Every absolute
  position fix has to come from perception: known landmarks, or matching
  against a map. Heading drift is therefore the main enemy, so a good gyro and
  careful odometry matter more than usual.

---

## 4. Odometry

### 4.1 Wheel odometry (differential / skid-steer)
For left and right side travel d_L, d_R and track width b:

```
d  = (d_R + d_L) / 2            # forward distance
Δθ = (d_R − d_L) / b            # heading change
x += d · cos(θ + Δθ/2)          # midpoint integration
y += d · sin(θ + Δθ/2)
θ += Δθ
```

**Implementation ideas**
* Combine the three wheels on each side with the **median**, not the mean. One
  wheel spinning in sand or hanging in the air then does not corrupt the side.
* On slopes, project the travelled distance onto the horizontal plane using
  pitch from the IMU.
* Covariance should grow with distance and with rotation. Rotation is where
  skid-steer odometry is worst.
* **Slip detection**: wheels on one side disagreeing, or wheel yaw rate
  disagreeing with gyro yaw rate. When it triggers, inflate the covariance or
  ignore the wheels.

### 4.2 IMU dead reckoning
Double-integrating acceleration diverges within seconds (position error grows
∝ t³ from bias). Use the IMU for **attitude and heading rate**, not position.
Zero-velocity updates (ZUPT) when stationary let the filter estimate the gyro
bias.

### 4.3 Visual odometry (VO)
Track features (ORB, FAST plus optical flow) between frames. Estimate motion
from the essential matrix (mono, scale unknown) or 3D–2D PnP (stereo or
RGB-D, metric). On Mars-like ground, texture is low and the shadow edges move
with the sun angle, so check the number of tracked features and use it to set
the covariance.

### 4.4 LiDAR odometry
Register consecutive scans (ICP / GICP / NDT, §7.4) to get relative motion.
It degenerates in geometrically featureless places (open flat ground, long
corridors). Monitor the conditioning of the registration Hessian.

---

## 5. Sensor fusion and filters

Fusion combines sensors whose errors are *complementary*, for example: encoders
are good short-term but slip; the gyro is smooth but drifts slowly; landmark
sightings and map matching are absolute but noisy or intermittent.

### 5.1 Complementary filter
The simplest fusion: high-pass one source and low-pass the other.

```
θ = α · (θ + ω_gyro · dt) + (1 − α) · θ_abs        α = τ / (τ + dt)
```

τ is the crossover time constant. It works well for heading (gyro + magnetometer
or landmark bearings) and for roll/pitch (gyro + accelerometer gravity). It has no
covariance, so you cannot do outlier gating. Use it as a baseline and sanity
check before writing a Kalman filter.

### 5.2 Kalman filter (KF)
Optimal for **linear** models with Gaussian noise.

```
predict:  x⁻ = F x + B u              P⁻ = F P Fᵀ + Q
update:   ν  = z − H x⁻               S  = H P⁻ Hᵀ + R
          K  = P⁻ Hᵀ S⁻¹
          x  = x⁻ + K ν               P  = (I − K H) P⁻     (use Joseph form for numerical safety)
```

* **Q** (process noise) says how much you distrust the motion model. **R**
  (measurement noise) says how much you distrust the sensor. Derive them from
  sensor specs and calibration, then fine-tune.
* ν is the **innovation**. If the filter is consistent, ν is zero-mean with
  covariance S.

### 5.3 Extended Kalman filter (EKF)
For nonlinear models x' = f(x, u), z = h(x): propagate the mean through f and
h, and the covariance through the Jacobians F = ∂f/∂x and H = ∂h/∂x.

* **The workhorse** of robot state estimation, e.g. `robot_localization`'s `ekf_node`.
* A typical 2D rover state is `[x, y, θ, v, ω]`, optionally plus gyro bias `b_g`.
  The prediction uses a constant-velocity model, or wheel odometry as the
  control input. Updates come from wheel velocities, the gyro, landmark
  range-bearing and scan-matching poses.
* Pitfalls:
  * Angles must be **wrapped** in the innovation (ν_θ = atan2(sin, cos)).
  * Jacobians must be re-derived when the model changes. Check them numerically
    with finite differences.
  * The filter breaks down when linearisation error is large: large
    uncertainty in θ with long-range measurements.
* Implementation ideas:
  * One generic `predict(f, F, Q)` / `update(z, h, H, R)` core, plus one
    small class per sensor that provides h, H, R and gating.
  * Keep a short history of states so that late measurements can be applied.

### 5.4 Unscented Kalman filter (UKF)
Instead of Jacobians, push **2n+1 sigma points** through the nonlinear
functions and recompute the mean and covariance.

```
λ = α²(n + κ) − n
χ₀ = x,  χᵢ = x ± (√((n+λ)P))ᵢ          i = 1..n
W₀ᵐ = λ/(n+λ),  W₀ᶜ = W₀ᵐ + (1 − α² + β),  Wᵢ = 1/(2(n+λ))
```

* Accurate to second order, needs no derivatives, and costs about the same as
  an EKF for small states.
* Angles need care: average angles on the circle (sum of sin and cos), not
  arithmetically.
* Choose it when Jacobians are painful or the nonlinearity is strong (e.g.
  range-bearing to close landmarks).

### 5.5 Error-state EKF (ESKF / indirect / multiplicative)
The standard for **3D attitude** (IMU-driven filters). The nominal state is
integrated with the full nonlinear IMU kinematics. The filter only estimates
the small *error* (δθ ∈ ℝ³ instead of a quaternion), which stays near zero, so
linearisation is accurate and there is no quaternion-norm constraint in the
covariance. See Solà, *Quaternion kinematics for the ESKF*.

### 5.6 Information filter
The KF in canonical form (Y = P⁻¹, y = P⁻¹x). Updates are additive, which
suits multi-robot and decentralised fusion. Prediction is expensive. Mostly of
conceptual value, and the bridge to factor graphs.

### 5.7 Particle filter (sequential Monte Carlo)
Represents the belief with N weighted samples, so it can represent
**multi-modal** distributions: "I am either near L3 or near L7".

```
for each particle i:
    xᵢ ← sample from motion model p(x | u, xᵢ)        # odometry + noise
    wᵢ ← wᵢ · p(z | xᵢ)                                # measurement likelihood
normalise w;   N_eff = 1 / Σ wᵢ²
if N_eff < N/2: low-variance (systematic) resample
```

* Ideal for **global localization** and **kidnapped-robot** recovery, which
  EKFs cannot do (they are unimodal).
* Cost grows with state dimension, so keep it to (x, y, θ). Do not put
  velocities and biases in the particles. Use Rao-Blackwellisation
  (FastSLAM-style) if you need more.
* Implementation ideas:
  * Use the odometry motion model with α₁…α₄ noise (Thrun ch. 5).
  * For landmarks, use a range-bearing Gaussian likelihood and multiply over
    detections. Work in log-weights to avoid underflow.
  * Augmented MCL (w_slow / w_fast) injects random particles when the
    likelihood drops. That is how you recover from kidnapping.
  * KLD-sampling adapts N to how spread out the belief is.
  * Publish the particles as a `PoseArray` and watch them in RViz. This is the
    best debugging tool for a PF.

### 5.8 Factor graphs and smoothing
Instead of filtering (marginalising the past away), keep a graph of states
and constraints (odometry, IMU pre-integration, landmark sightings, loop closures) and solve
a nonlinear least-squares problem. **iSAM2** (GTSAM) does this incrementally
in real time. It is more accurate than filtering because old linearisations
get corrected, and it is the backbone of modern SLAM (LIO-SAM, ORB-SLAM3).

### 5.9 Which filter when

| Situation | Choose |
|---|---|
| Heading from gyro + absolute reference, quick and simple | Complementary |
| 2D pose from wheels + IMU (+ landmarks) | EKF (or `robot_localization`) |
| Strong nonlinearity, Jacobians painful | UKF |
| Full 3D attitude from an IMU | ESKF |
| Global localization or kidnapping against a known map | Particle filter (MCL) |
| Many sensors, loop closures, best accuracy | Factor graph (GTSAM / iSAM2) |

### 5.10 Making any filter behave
* **Consistency checks**:
  * NEES (normalised estimation error squared, needs ground truth, which the
    sim provides).
  * NIS (normalised innovation squared, needs no ground truth).
  * Both should follow a χ² distribution. A filter whose 3σ bounds do not
    contain the error is overconfident, and overconfident filters reject good
    data.
* **Outlier gating**: reject a measurement if its Mahalanobis distance
  d² = νᵀ S⁻¹ ν exceeds the χ² threshold (95 %: 3.84 for 1 DoF, 5.99 for 2,
  7.81 for 3).
* **Observability**: a filter cannot estimate what no sensor constrains. For
  example, gyro bias is unobservable without an absolute heading or standstill.
* **Differential vs absolute inputs**: two sources of absolute yaw that
  disagree will fight. Fuse one as absolute, the other as a rate or difference.

---

## 6. Localization and SLAM

### 6.1 Local vs global
* **Local** (relative): odometry + IMU in an EKF. Smooth, used for control.
* **Global**: references the map (landmarks, map matching). With no GNSS,
  this is the only source of absolute position. It corrects
  drift and publishes `map → odom`.
* The common ROS pattern is **dual EKF**: an `odom` EKF (wheels + IMU) and a
  `map` EKF (the same plus absolute measurements).

### 6.2 Landmark-based localization
With known landmarks (the MarsYard has 15 ArUco boards whose positions are in
`rover_tools/config/marsyard_map.yaml`):
* The measurement is range and bearing (from PnP on the marker corners), or
  bearing only (mono camera, far range).
* With known correspondence (the marker id gives the landmark) you can use an
  EKF update directly. With unknown correspondence you need data association
  (nearest neighbour, JCBB) or a PF.
* Measurement noise grows with distance and viewing angle. Characterise it in
  sim against ground truth instead of guessing.

### 6.3 Map-based (scan-matching) localization
Match live LiDAR / depth scans against a prior map:
* AMCL (PF with a likelihood field) for 2D occupancy maps.
* NDT or ICP for 3D point-cloud maps.
* Height-map matching for terrain.

### 6.4 Global localization and the kidnapped robot
At start-up, or after being moved (dragged, slipped, teleported), the robot
does not know where it is. PFs initialised uniformly can solve it.
Place-recognition descriptors (Scan Context for LiDAR, DBoW / NetVLAD for
images) can propose candidate poses that a local method then refines.

### 6.5 SLAM (when there is no map)
| Family | Idea | Examples |
|---|---|---|
| EKF-SLAM | Landmarks in the state vector; O(n²) | Classic, educational |
| FastSLAM | PF over trajectory, one small EKF per landmark | Rao-Blackwellised |
| Graph SLAM | Poses + constraints, solved by least squares; loop closures | Cartographer, slam_toolbox, RTAB-Map |
| LiDAR(-inertial) | Feature- or point-based scan registration + IMU | LOAM, LIO-SAM, FAST-LIO2, KISS-ICP |
| Visual(-inertial) | Feature tracking + bundle adjustment | ORB-SLAM3, VINS-Fusion, OpenVINS |

On a Mars-like yard, 2D SLAM (slam_toolbox) works poorly because the ground
itself is the "wall". Use 3D LiDAR SLAM or an elevation-map approach.

---

## 7. Perception

### 7.1 LiDAR point cloud pipeline

```
raw cloud ─► deskew ─► crop / range filter ─► voxel downsample ─► outlier removal
          ─► ground segmentation ─► (non-ground) clustering ─► objects / obstacles
          └► (ground) elevation map ─► traversability
```

1. **Deskew (motion compensation)**: a spinning LiDAR collects a scan over
   about 100 ms while the rover moves. Use IMU or odometry to transform each
   point to a common time.
2. **Crop and range filter**: remove points that hit the rover itself (crop a
   box around `base_link`), and points that are too near or too far.
3. **Voxel-grid downsampling**: one point (the centroid) per voxel (e.g. 5–10 cm).
   This gives uniform density and is orders of magnitude faster downstream.
4. **Outlier removal**:
   * *Statistical*: drop points whose mean distance to their k nearest
     neighbours is more than n·σ above the global mean.
   * *Radius*: drop points with fewer than m neighbours within r.
5. **Ground segmentation**:
   * Global **RANSAC plane** fit (§7.3). Fine on flat floors, wrong on slopes.
   * **Grid-based**: split into cells and compare min height or local slope
     against thresholds.
   * Ring- or concentric-zone methods (Patchwork++). They fit many small
     planes and suit uneven terrain.
6. **Clustering** of non-ground points into objects: **Euclidean clustering**
   (region growing with a distance threshold) or **DBSCAN** (§7.3).
7. Per cluster: a bounding box (axis-aligned, or oriented via PCA), centroid,
   size and height, then classify (rock, landmark post, …).

**Data structures**: a **k-d tree** for nearest-neighbour queries (O(log n));
voxel hashing for very large clouds. Libraries: PCL (C++), Open3D (Python/C++),
`small_gicp`, `numpy` + `scipy.spatial.cKDTree` for prototypes.

### 7.2 Intel RealSense (stereo depth camera)
The **D435 / D435i** is an *active stereo* camera. Two global-shutter IR
cameras 50 mm apart compute disparity. An IR projector adds texture indoors;
outdoors, sunlight washes the pattern out, but passive stereo on natural
texture still works. There is also an RGB camera, and on the D435i an IMU.

* **Depth from disparity**: z = f·b / d. The error grows **quadratically**
  with range:

  ```
  σ_z ≈ z² · σ_d / (f · b)
  ```

  With b = 50 mm, f ≈ 650 px at 1280 px width and σ_d ≈ 0.08 px, that is
  about 2.5 mm at 1 m and about 6 cm at 5 m. Treat RealSense depth as
  **reliable to ~4–5 m**. Its minimum range is about 0.2–0.3 m.
* **FOV**: depth ≈ 87° × 58°, RGB ≈ 69° × 42°. Depth runs at up to 1280×720 at
  30 fps (90 fps at lower resolution).
* **Deprojection** (pixel → 3D, pinhole model):
  x = (u − cₓ)·z / fₓ, y = (v − c_y)·z / f_y, in the **optical** frame.
* **Alignment**: depth and colour come from different sensors. Use the aligned
  topic (`aligned_depth_to_color`) when you need colour per depth pixel. In
  Gazebo you can give both sensors the same pose and intrinsics so they are
  aligned by construction.
* **Post-processing filters** (the RealSense SDK has them, and they are easy to
  reproduce):
  * *decimation*: reduce resolution;
  * *spatial*: edge-preserving smoothing;
  * *temporal*: average over frames, using persistence;
  * *hole filling*.
* **Typical use on a rover**:
  * close-range obstacle detection and terrain shape directly in front (rocks,
    holes, step edges) that a mast LiDAR may miss;
  * colour + depth for object detection (YOLO on RGB → depth at the bounding box
    → 3D position);
  * ArUco + depth for landmark range;
  * visual-inertial odometry (D435i IMU).
* Treat its cloud like a LiDAR cloud, with a range-dependent noise model. Voxel
  filtering matters even more here: 640×480 gives 300 k points per frame.

### 7.3 Core algorithms explained

#### RANSAC (RANdom SAmple Consensus)
Fit a model in the presence of many outliers.

```
best = None
repeat N times:
    sample the minimal set (3 points for a plane, 2 for a line)
    fit the model to the sample
    inliers = points with distance to the model < t
    if |inliers| > |best inliers|: best = model, inliers
refit the model on all best inliers (least squares)
```

* The number of iterations needed for success probability p with inlier ratio
  w and sample size s is **N = log(1 − p) / log(1 − wˢ)**. For a plane
  (s = 3), w = 0.5 and p = 0.99 that is N ≈ 35.
* t (the inlier threshold) is the key parameter. Set it to about 2–3× the sensor
  noise.
* Uses: ground plane, walls, fitting a line to a marker edge, robust
  homography/essential-matrix estimation in vision, rejecting bad ICP
  correspondences.
* Variants: MSAC/MLESAC (score by residual, not by count), PROSAC (guided
  sampling), and sequential RANSAC (remove inliers, fit again → multiple planes).
* Limitation: it finds **one dominant** model. On rolling terrain a single
  ground plane is wrong. Fit locally per grid cell instead.

#### DBSCAN (Density-Based Spatial Clustering of Applications with Noise)
Clusters points by density, without knowing how many clusters there are.

* Parameters: **ε** (neighbourhood radius) and **minPts**.
  * A **core** point has ≥ minPts neighbours within ε.
  * A **border** point is within ε of a core point.
  * Everything else is **noise**.
* Clusters are the connected components of core points, plus their border points.
* Strengths: arbitrary cluster shapes, built-in noise rejection, no k.
* Weaknesses: one global ε cannot fit both dense (near) and sparse (far) LiDAR
  regions. Either make ε range-dependent, or use **HDBSCAN** (a hierarchy over ε).
* Complexity O(n log n) with a k-d tree, so downsample first.
* Compared with k-means: k-means needs k, assumes convex blobs and assigns every
  point. Do not use it for obstacles. Euclidean clustering is DBSCAN with
  minPts = 1 plus a minimum cluster size.
* Typical rover values on a voxelised cloud: ε ≈ 0.2–0.4 m, minPts ≈ 5–10.

#### ICP (Iterative Closest Point) and variants
Align a source cloud to a target cloud.

```
T = initial guess (from odometry!)
repeat until converged:
    for each source point: find the nearest target point (k-d tree)
    reject bad pairs (distance threshold, RANSAC, normal compatibility)
    solve for the rigid T minimising Σ‖T·pᵢ − qᵢ‖²   (closed form via SVD)
```

* **Point-to-plane** ICP minimises the distance to the target's tangent plane.
  It converges much faster on structured scenes.
* **GICP** models each point as a local Gaussian (plane-to-plane). It is
  robust and widely used.
* ICP needs a good initial guess, because it converges to local minima. Always
  seed it with odometry.

#### NDT (Normal Distributions Transform)
Voxelise the target, store a Gaussian (mean, covariance) per voxel, and
maximise the likelihood of the source points by Newton's method. It is
smoother than ICP and good for matching to large prior maps.

#### PCA and surface normals
The covariance of a point's k-neighbourhood: its smallest eigenvector is the
**normal**, and the ratio of eigenvalues gives planarity / roughness. Use it for
slope (angle of the normal to vertical) in traversability, for oriented
bounding boxes, and for point-to-plane ICP.

#### Hough transform
Voting in parameter space (lines: ρ = x cosθ + y sinθ). Robust to gaps and
noise. Useful for lane or edge lines in images and for 2D line extraction from
scans.

#### ArUco / fiducials and PnP
Detect square markers, decode the id, then solve **Perspective-n-Point** with
the four corners and the known marker size to get the marker pose in the
camera frame. Range error grows with distance. At grazing angles the
orientation is ambiguous (two solutions), so prefer range-bearing over full
pose far away.

### 7.4 Map representations
| Representation | What | Good for |
|---|---|---|
| **Occupancy grid** (2D) | P(occupied) per cell, stored as **log-odds** l += l_occ / l_free per ray | Indoor, flat ground, AMCL, Nav2 costmaps |
| **Elevation map** (2.5D) | Height (+ variance) per cell, fused over time | Outdoor rough terrain, which is what a rover needs |
| **Traversability map** | Cost from slope, roughness, step height, (semantic class) | Planning on terrain |
| **OctoMap / voxels** (3D) | Octree occupancy | Overhangs, arms, drones |
| **Point-cloud map** | Raw or voxelised points | Scan-matching localization (NDT/ICP) |

**Traversability idea**: per cell, compute slope (from the normal), roughness
(height std-dev or plane-fit residual) and step (max height difference to
neighbours). Normalise each against the rover's limits (max climbable slope,
wheel radius 0.11 m → step limit of a few cm to about 0.1 m for a
rocker-bogie) and combine them with weights. Cells above any hard limit are
lethal. Then **inflate** by the rover's footprint radius so the planner can
treat the rover as a point.

---

## 8. Navigation

### 8.1 Architecture
* **Global planner**: a path from start to goal on the (possibly stale) map.
  Runs at about 1 Hz, or on demand.
* **Local planner / controller**: follows the path at 10–50 Hz, reacts to
  fresh sensor data and to dynamics, and outputs `/cmd_vel`.
* **Behaviour layer**: sequencing, retries, recovery (back up, rotate, replan,
  clear costmap). Nav2 uses behaviour trees for this.
* **Costmaps**: a global one (large, static + slow layers) and a local one
  (rolling window around the robot, fast obstacle layer), each with an
  inflation layer.

### 8.2 Global planners

| Algorithm | Type | Optimal? | Notes |
|---|---|---|---|
| **Dijkstra** | Graph search | Yes | Explores uniformly; A* with h = 0 |
| **A\*** | Graph search, f = g + h | Yes, if h is admissible | The default. h = Euclidean or octile distance on 8-connected grids |
| **Weighted A\*** | f = g + ε·h | Within ε of optimal | Much faster, slightly suboptimal |
| **Theta\* / Lazy Theta\*** | Any-angle A* | Near | Line-of-sight shortcuts give no zig-zag grid paths |
| **D\* Lite / LPA\*** | Incremental search | Yes | Repairs the path cheaply when the map changes. The classic for rovers discovering terrain (Field D\*, a variant, ran on NASA's Mars Exploration Rovers) |
| **Hybrid A\*** | Search over (x, y, θ) with motion primitives | No, but kinematically feasible | Car-like or minimum-turn-radius paths. Nav2 Smac Hybrid |
| **State lattice** | Search over a precomputed set of feasible motions | Within the lattice | Smooth, feasible; used in autonomous cars |
| **RRT** | Sampling, single query | No (probabilistically complete) | Fast in high dimensions and continuous spaces |
| **RRT\*** / Informed RRT\* | Sampling with rewiring | Asymptotically | Paths improve over time |
| **PRM** | Sampling roadmap, multi-query | Asymptotically (PRM\*) | Build once, query many times |

**Implementation ideas**
* **Grid A\***:
  * Store the costmap as a 2D array. Use a binary heap keyed on f and
    8-connected moves with costs 1 / √2.
  * Edge cost = distance × (1 + w · traversability cost).
  * The heuristic must stay admissible (≤ true cost), so do not multiply it
    by terrain cost.
  * Break ties toward larger g, which gives straighter paths. Reconstruct the
    path through a parent map.
* **Post-processing**: line-of-sight shortcutting, then smoothing (gradient
  descent between data and smoothness terms, or fitting splines). Then
  **velocity profiling**: slow down in curvature, on slopes and near obstacles.
* **Hybrid A\***:
  * Discretise (x, y, θ) with θ in about 5–10° bins.
  * Expand with a few arcs (left / straight / right, forward / reverse, and
    pivot for skid-steer).
  * Use a heuristic = max(2D A* cost-to-go, non-holonomic distance), and
    analytic expansion (Reeds-Shepp / Dubins) when near the goal.
* **D\* Lite**: plan backwards from the goal. When costmap cells change, update
  only the affected vertices' rhs/g values. It is the natural fit when the
  LiDAR keeps revealing new terrain.
* **RRT**: sample a random point (bias 5–10 % toward the goal), steer from the
  nearest node by a step, keep it if the edge is collision-free, and stop when
  the goal is within reach. For RRT\*, choose the best parent within a radius
  and rewire the neighbours.

### 8.3 Local planners and path-following controllers

| Method | Idea | Strengths | Weaknesses |
|---|---|---|---|
| **Pure pursuit** | Steer along the arc to a lookahead point: κ = 2 sin α / L_d, ω = v·κ | Simple, robust, intuitive tuning | Cuts corners; the lookahead L_d trades stability against tracking |
| **Regulated pure pursuit** | PP + speed reduction in curvature and near obstacles, adaptive L_d | Practical default (Nav2) | Still a path follower, not an avoider |
| **Stanley** | δ = ψ_e + atan(k·e / v) | Good cross-track convergence | Designed for front-steered cars |
| **PID on heading / cross-track** | Classic loops | Trivial to implement | Needs gain scheduling over speed |
| **DWA / DWB** | Sample (v, ω) within the dynamic window, simulate short trajectories, score them (path distance, goal, obstacles) | Handles dynamics and obstacles | Myopic; tuning the score weights |
| **TEB** (Timed Elastic Band) | Optimise a time-parametrised band of poses under constraints | Smooth, time-optimal, handles obstacles | Heavy; can get stuck in local minima |
| **MPC** | Optimise the control sequence over a horizon with a model, apply the first step | Explicit constraints (speed, accel, slope), predictive | Needs a model and a solver; compute |
| **MPPI** | Sampling-based MPC: thousands of noisy rollouts weighted by cost | Handles non-convex costs; parallelises well (available in Nav2) | Compute; tuning temperature and noise |
| **VFH / VFH+** | Polar histogram of obstacle density, steer into a free valley | Reactive, cheap | No global awareness |
| **Artificial potential fields** | Goal attracts, obstacles repel, follow the gradient | Very simple | Local minima, oscillation in narrow passages |

**Implementation ideas**
* **Pure pursuit for this rover**:
  * Find the closest path point, then the point at distance L_d ahead (or
    interpolate along segments).
  * Transform it into `base_link` and compute the curvature.
  * Scale v down with curvature and slope.
  * If the heading error exceeds about 60°, **pivot in place** first
    (skid-steer can), but pivots cost odometry accuracy (§3), so prefer
    gentle arcs.
  * Make L_d proportional to speed (L_d = k·v, clamped).
* **DWA**:
  * The window is the (v, ω) reachable within one control period given the
    acceleration limits.
  * For each sample, roll out 1–3 s on the costmap and reject any trajectory
    that collides.
  * Score = α·heading-to-path + β·clearance + γ·velocity, and pick the maximum.
* **MPC**: use a unicycle model with state (x, y, θ), inputs (v, ω), a horizon
  of 1–3 s, and a cost on tracking error + control effort + terrain cost.
  Constraints are the speed and acceleration limits. Prototype with CasADi or
  acados, warm-starting with the previous solution.
* **Rough terrain**: the controller should read the traversability map, not
  just the obstacles. Slow down on slopes, and penalise lateral slopes more
  than longitudinal ones (rollover and side-slip).

### 8.4 Nav2 in one paragraph
Nav2 = map server / costmaps (static, obstacle, voxel, inflation layers) +
planner server (NavFn, Smac 2D / Hybrid / Lattice, Theta\*) + controller
server (DWB, Regulated PP, MPPI, …) + behaviour-tree navigator + recovery
behaviours. It expects `map → odom → base_link` TF and an odometry topic. For
rough terrain, feed it a costmap layer built from your traversability map
instead of the default 2D obstacle layer.

### 8.5 Rover-specific lessons
* Skid-steer turning is expensive: it costs energy, scrubs wheels and hurts
  odometry. Planners should penalise heading changes, and controllers should
  prefer arcs.
* Plan on traversability, not on binary obstacles. Rocks are fine to climb up
  to a point, and loose slopes are not.
* Replan as perception extends the map (D\* Lite or periodic A\*), and keep the
  local planner's view small and fresh.
* Goal tolerance must be larger than your localization uncertainty, or the
  rover will circle the goal forever.

---

## 9. Things to build in this simulator

Ideas ordered roughly by dependency. The tools in `rover_tools` measure
everything against ground truth.

1. **Wheel odometry** from `/wheel_encoders` → `/odometry/wheel` + TF
   `odom → base_footprint`. Calibrate the effective track width on the flat
   world, then see what the MarsYard does to it.
2. **IMU + EKF**: add an IMU (`docs/adding_sensors.md`), fuse the gyro with
   wheels, and compare complementary, EKF and UKF versions. Check NEES/NIS.
3. **Landmark particle filter**: add the RealSense or an RGB camera, detect the
   ArUco boards, and build MCL with global localization and kidnapping
   (teleport the rover with `gz service`, see `robot_reference.md`). Then
   add a landmark EKF as the `map → odom` source, with Mahalanobis outlier
   gating.
4. **Perception**: add a LiDAR. Build ground segmentation (RANSAC vs grid),
   DBSCAN clustering of rocks and landmark posts, and an elevation +
   traversability map. Compare it against the true heightmap.
5. **LiDAR / visual odometry**: ICP / GICP between scans, fused into the EKF.
6. **Planning**: A\* on the traversability map, then Hybrid A\* or D\* Lite.
   Compare path length, cost and planning time.
7. **Control**: pure pursuit, then DWA or MPC. Replace `drive_route.py`
   (which steers on ground truth) with your own closed loop.
8. **Full autonomy**: random start (`start:=S1..S9`, random `yaw`), visit
   W1–W9 in order with no ground truth in the loop, and measure the final
   error at each waypoint.

---

## 10. Further reading
* S. Thrun, W. Burgard, D. Fox: *Probabilistic Robotics*. Bayes, KF/EKF/UKF, PF, MCL, SLAM. **The** reference.
* R. Siegwart, I. Nourbakhsh, D. Scaramuzza: *Introduction to Autonomous Mobile Robots*. Kinematics, sensors, odometry.
* T. Barfoot: *State Estimation for Robotics* (free PDF). Rigorous estimation on Lie groups.
* J. Solà: *Quaternion kinematics for the error-state Kalman filter* (arXiv 1711.02508).
* S. LaValle: *Planning Algorithms* (free online). Search and sampling-based planning.
* M. Fischler, R. Bolles: *Random Sample Consensus*, 1981. M. Ester et al.: *DBSCAN*, KDD 1996.
* A. Segal et al.: *Generalized-ICP*, RSS 2009. P. Biber: *NDT*, IROS 2003.
* S. Koenig, M. Likhachev: *D\* Lite*, AAAI 2002. D. Dolgov et al.: *Hybrid A\**, 2008/2010.
* P. Fankhauser et al.: *Probabilistic Terrain Mapping for Mobile Robots* (elevation_mapping), RA-L 2018.
* Intel RealSense D400 datasheet and *Depth camera tuning best practices* white paper.
* Docs: `robot_localization`, Nav2 (<https://docs.nav2.org>), PCL, Open3D, GTSAM.
