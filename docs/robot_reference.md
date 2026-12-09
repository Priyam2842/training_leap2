# Robot & simulation reference

## The rover

Aries is a six-wheel **rocker-bogie** rover. On each side a rocker carries the
front wheel and a bogie with the middle and rear wheels. A **differential
bar** couples the two rockers: when one rises the other falls by the same
angle, and the chassis pitch is the average of the two. In simulation,
`rover_gazebo/scripts/rocker_differential.py` emulates the bar.

It is driven as a **skid-steer** vehicle: the three wheels on a side get the
same command, and there are no steering joints. Every turn scrubs the wheels
sideways.

| Parameter | Value | Notes |
|---|---|---|
| Wheel radius | **0.110 m** | |
| Wheel separation (geometric) | **0.759 m** | Left vs right wheel centres. The effective value for skid-steer odometry is about 9 % larger and terrain-dependent. |
| Wheel x-positions (in `base_link`) | rear −0.32 m, middle −0.07 m, front +0.23 m | Wheelbase 0.55 m |
| `base_link` height above ground | 0.206 m | `base_footprint` is its ground projection |
| Total mass | 90 kg | |
| Wheel encoders | 4096 ticks/rev at the wheel, 50 Hz | 0.169 mm travel per tick |
| Chassis top / mast top | ≈ 0.36 m / ≈ 0.74 m above `base_link` | Sensor mounting, see `adding_sensors.md` |
| Sensible speeds | ≤ 0.5–0.8 m/s, ≤ 1 rad/s | |

**Wheel slip.** The wheels run on simulated granular soil (Gazebo
`WheelSlip` + μ ≈ 0.65), so they slip longitudinally, and laterally in turns.
Encoders measure wheel rotation, not ground motion.

## Frames

```
world (MarsYard survey frame, ENU, origin = S1)    ← ground truth only
map                                                ← your global localization
 └─ odom                                           ← your odometry / local EKF
     └─ base_footprint                             ← robot root (URDF)
         └─ base_link
             ├─ rockers, bogies, wheels            (/joint_states)
             └─ sensors                            (sensors.xacro)
```

Robot: x forward, y left, z up (REP-103). World: ENU. Frame roles follow
REP-105. Before an odometry node runs, use `base_footprint` as RViz's Fixed Frame.

## Topics

| Topic | Type | Rate | |
|---|---|---|---|
| `/wheel_encoders` | `sensor_msgs/JointState` | 50 Hz | `name` = `[L_1, L_2, L_3, R_1, R_2, R_3]_Wheel_Joint` (1 = rear, 2 = middle, 3 = front). `position` = accumulated angle [rad], tick-quantised. `velocity` [rad/s] from tick differences. |
| `/wheel_ticks` | `std_msgs/Int64MultiArray` | 50 Hz | Same reading as raw counts |
| `/joint_states` | `sensor_msgs/JointState` | ~1 kHz | For `robot_state_publisher` |
| `/cmd_vel` | `geometry_msgs/Twist` | | `linear.x` [m/s], `angular.z` [rad/s] |
| `/clock` | `rosgraph_msgs/Clock` | | Run every node with `use_sim_time: true` |
| `/ground_truth/odom` | `nav_msgs/Odometry` | 50 Hz | Exact pose of `base_footprint` in `world`. **Evaluation only.** |
| `/eval/*` | | | From `trajectory_evaluator.py` |
| `/sim/*` | | | Simulator internals (exact joint angles, rocker commands). Treat them like ground truth. |

Encoder realism can be tuned in `rover_gazebo/config/wheel_encoders.yaml`
(`ticks_per_rev`, `tick_drop_prob` for random missed ticks).

## MarsYard

A 44 × 44 m heightmap built from the organisers' photogrammetry survey,
leveled to the surveyed coordinates (±2 cm), with rock ridges, craters and
slopes up to about 30°. Coordinates are in `rover_tools/config/marsyard_map.yaml`.

* **S1–S9**: official start points (`start:=S4`).
* **W1–W9**: traverse waypoints. **P1**: sampling location.
* **L1–L15**: ArUco landmark boards. Dictionary `DICT_5X5_100`, id = 50 + n,
  marker side 0.30 m, marker centre 0.433 m above the landmark base. They are
  physical obstacles.
* **GNSS-denied**, as at ERC. There is no NavSat system or geodetic origin.
  Global position comes from the landmarks (or map matching).

The ridge just west of S1 will stop the rover if you turn left early. The
`drive_route.py` routes (S1 → W8 → W9 → S4/back) are checked to be drivable.

## Handy commands

```bash
ros2 run tf2_tools view_frames
ros2 topic echo /wheel_encoders --once
ros2 bag record -o run1 /wheel_encoders /ground_truth/odom /tf /tf_static /clock /cmd_vel
ros2 bag play run1 --clock          # replay; nodes need use_sim_time
gz topic -l                         # Gazebo-side topics
# Teleport the rover (kidnapped-robot tests):
gz service -s /world/marsyard/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
   --timeout 2000 --req 'name: "rover", position: {x: 5.0, y: 13.0, z: 0.3}'
# View the model alone, with joint sliders:
ros2 launch rover_description display.launch.py
```
