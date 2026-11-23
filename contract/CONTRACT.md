# Simulator-to-Stack Contract

<!-- Generated from contract/interfaces.yaml by `./arc contract doc`. Do not edit by hand. -->

This is the interface every simulator backend must present and the robot stack may rely on. It sits at the real robot's hardware boundary: `/cmd_vel` into the chassis, `aim_solution` into the gimbal board, and sensors and state out. Anything behind those boards is private to a backend.

ROS 2 Humble, default domain 42, `use_sim_time: true` for simulated sensors and controllers, time from `/clock`.
Injected referee test-state heartbeats use wall time to match consumer freshness checks.

## Namespaces

- Robot namespace: `<robot_id>`, matching `^(red|blue)_[a-z]+(_[0-9]+)?$`.
- Topics: /<robot_id><name> for scope robot; <name> unchanged for scope global.
- TF: one global /tf and /tf_static; per-robot frames are prefixed <robot_id>/.
- Shared frames: `map`, `world`.
- Single-robot compatibility mode: empty namespace, names exactly as below.

## Commands: stack to robot

| Topic | Type | Scope | Frame | Rate (Hz) | Notes |
|---|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | robot | base_footprint (body velocity) |  |  |
| `aim_solution` | `cv_auto_aim_interfaces/msg/AimSolution` | robot | gimbal_inertial |  |  |

## Sensors: robot to stack

| Topic | Type | Scope | Frame | Rate (Hz) | Notes |
|---|---|---|---|---|---|
| `/odin1/cloud_raw` | `sensor_msgs/msg/PointCloud2` | robot | lidar | 10 | Odin1 driver layout (firmware 0.13.1): x/y/z FLOAT32, intensity UINT8, confidence UINT16, offset_time FLOAT32, in that order (packed, point_step 19; the real byte offsets are unconfirmed, read fields by name). Simulated: confidence 1000 and offset_time 0 on every point (gpu_lidar renders a frame at one instant). Organized, at most 240 x 180 points; 120 x 90 deg; 0.20-30 m; non-finite out of range. imu -> lidar is the Odin1 firmware vendor default extrinsic, not per-unit calibration. |
| `/odin1/imu` | `sensor_msgs/msg/Imu` | robot | imu | 400 |  |
| `gimbal/attitude` | `cv_auto_aim_interfaces/msg/GimbalAttitude` | robot | gimbal_inertial | 100 |  |
| `/image_raw` | `sensor_msgs/msg/Image` | robot | camera_optical_frame |  | Aim camera (sentry_autoaim_sim/config/camera.yaml): 640 x 480, 79.2 deg, fx = fy = 386.8. Not the operator camera. The production detector reads the Basler or RealSense directly, not this topic; a ROS-image input for the detector is a known gap. |
| `/camera_info` | `sensor_msgs/msg/CameraInfo` | robot | camera_optical_frame |  |  |
| `detector/armors` | `cv_auto_aim_interfaces/msg/Armors` | robot | camera_optical_frame |  | IDEALIZED. Published by gt_armor_detector.py from the plate truth, in the production detector's message, so the real tracker consumes it unchanged. On the robot, CV_Detection's detector publishes it from camera images. Latency, noise and dropout are injectable and 0 by default. |

## State: robot to stack

| Topic | Type | Scope | Frame | Rate (Hz) | Notes |
|---|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | global |  |  |  |
| `/joint_states` | `sensor_msgs/msg/JointState` | robot |  | 100 | Must carry the joint names below; robot_state_publisher builds the TF tree below base_footprint from them and the robot description. |
| `/tf` | `tf2_msgs/msg/TFMessage` | global |  |  | global; per-robot frames are prefixed in multi-robot mode |
| `/mission/state` | `std_msgs/msg/String` | robot |  |  | XML executor in Match Autonomy; legacy production policy in Navigation validation. |
| `/behavior/state` | `std_msgs/msg/String` | robot |  |  | XML file, mission, action mode, goal, detail, and active tree nodes as JSON. |

## Ground truth: simulator only

| Topic | Type | Scope | Frame | Rate (Hz) | Notes |
|---|---|---|---|---|---|
| `/robot/odometry` | `nav_msgs/msg/Odometry` | robot | odom -> base_footprint | 50 | Ground truth today, and Nav2 consumes it (odom_topic). The pose is the WORLD pose: the odom frame coincides with the arena frame (Gazebo's OdometryPublisher adds no offset), so a Red-zone spawn reads x = -5.25. The twist, linear and angular, is in the body frame (child_frame_id base_footprint). The real robot gets odometry from Odin localization instead; truth moves to /sim/truth/odometry once a simulated localization path exists. |
| `/sim/armor_truth` | `vision_msgs/msg/Detection3DArray` | global |  |  |  |
| `/aim_target/plate_pose` | `nav_msgs/msg/Odometry` | global |  |  |  |
| `/aim_target/plate_<i>/pose` | `nav_msgs/msg/Odometry` | global |  | 200 | The four-plate opponent's plates, i = 0..3, from Gazebo. The ideal detector, the armor truth and the aim metrics read them. |
| `/aim_target/t0` | `std_msgs/msg/Float64` | global |  |  | simulation time the opponent's trajectory starts (latched) |

## Validation: the stack scored against truth, simulator only

| Topic | Type | Scope | Frame | Rate (Hz) | Notes |
|---|---|---|---|---|---|
| `/aim/error` | `geometry_msgs/msg/Vector3Stamped` | global |  |  | aim_metrics.py, the commanded aim against the true plate |
| `/aim/hit` | `std_msgs/msg/Bool` | global |  |  | does the aim ray cross the true plate rectangle (no projectile is fired) |
| `/aim/truth_error` | `geometry_msgs/msg/Vector3Stamped` | global |  |  | aim_truth_eval.py, the production aim solution against /sim/armor_truth |
| `/aim/plate_visible` | `std_msgs/msg/Bool` | global |  |  |  |
| `/aim/commanded` | `geometry_msgs/msg/Vector3Stamped` | global |  |  | what the virtual Type C board was told, for the metrics |

## Referee

| Topic | Type | Scope | Frame | Rate (Hz) | Notes |
|---|---|---|---|---|---|
| `/game_status` | `rm_decision_interfaces/msg/GameStatus` | global |  |  |  |
| `/robot_status` | `rm_decision_interfaces/msg/RobotStatus` | global |  |  | one robot today; becomes per-robot when the referee is live |
| `/all_robot_hp` | `rm_decision_interfaces/msg/AllRobotHP` | global |  |  |  |

## Operator

| Topic | Type | Scope | Frame | Rate (Hz) | Notes |
|---|---|---|---|---|---|
| `/camera/image` | `sensor_msgs/msg/Image` | robot | camera_optical | 30 | operator first-person camera, 640 x 480, 1.2 rad; not the aim camera |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | robot | camera_optical | 30 | fx = fy = 467.7, cx = 320, cy = 240 (640 x 480 over 1.2 rad) |
| `/aim_target/cmd_vel_world` | `geometry_msgs/msg/Twist` | global |  |  | the controller drives the opponent in the world frame (manual mode) |
| `/aim_target/cmd_vel` | `geometry_msgs/msg/Twist` | global |  |  | the same in the opponent's body frame |
| `/referee_sim/set_game_status` | `rm_decision_interfaces/msg/GameStatus` | global |  |  |  |
| `/referee_sim/set_robot_status` | `rm_decision_interfaces/msg/RobotStatus` | global |  |  |  |

Production nodes must not subscribe to a truth or validation topic outside a validation scenario; `./arc check --live` checks this for the auto-aim nodes. In autonomy mode, Nav2 consumes production planar `/robot/odometry` derived from explicitly emulated Odin output; the physical estimator is absent. Non-autonomy odometry is Gazebo truth. `detector/armors` is a sensor topic, but in simulation it is idealized: computed from truth, not from a camera image.

## TF tree, per robot

| Parent | Child | Published by |
|---|---|---|
| `map` | `odom` | localization (not in simulation yet) |
| `odom` | `base_footprint` | backend (ground-truth odometry) |
| `base_footprint` | `turret_link` | robot_state_publisher |
| `turret_link` | `pitch_link` | robot_state_publisher |
| `turret_link` | `odin1_link` | robot_state_publisher |
| `odin1_link` | `lidar` | robot_state_publisher |
| `odin1_link` | `imu` | robot_state_publisher |
| `pitch_link` | `camera_link` | robot_state_publisher |
| `camera_link` | `camera_optical` | robot_state_publisher |

Variant `aim_gimbal`, when gimbal: tracking (combined_sim.launch.py, gimbal_mode:=tracking): joints `yaw_joint` added; `turret_link -> pitch_link` replaced by `turret_link -> gimbal_yaw_link`, `gimbal_yaw_link -> pitch_link`.

The `odom` frame coincides with the world (arena) frame: odometry is the world pose, not the pose relative to the spawn. Twist is in the body frame.

## Joint states

`/joint_states` must name these joints, for `robot_state_publisher`:

- `fl_steer_joint`
- `fr_steer_joint`
- `rl_steer_joint`
- `rr_steer_joint`
- `fl_wheel_joint`
- `fr_wheel_joint`
- `rl_wheel_joint`
- `rr_wheel_joint`
- `pitch_joint`

## Operator camera

640 x 480, 1.2 rad horizontal: `fx = fy = 467.7`, `cx = 320`, `cy = 240`. This is not the auto-aim camera; see docs/CONVENTIONS.md, "Cameras".

## Drivetrains

Supported: `swerve`. These do not port directly to a PhysX-based backend:

- `mecanum`: Rollers are modelled as anisotropic tyre friction along a direction fixed in the body frame (fdir1, expressed in base_footprint). PhysX-based backends have no equivalent; they need modelled rollers or another contact model.
- `xdrive`: Omni rollers are modelled as low tyre friction along the wheel axle, a direction fixed in the wheel frame. PhysX materials have no direction-dependent friction either, so the same limitation applies.

Aim frames carried in message headers: `gimbal_inertial`, `camera_optical_frame`.

## Services and actions

| Name | Kind | Type | Scope | Status |
|---|---|---|---|---|
| `navigate_to_pose` | action | `nav2_msgs/action/NavigateToPose` | robot | provided by Nav2 (not started by the simulator yet) |
| `/aim_target_driver/reset_target` | service | `std_srvs/srv/Trigger` | global | auto-aim simulation fixture |
| `/sim/reset` | service | `std_srvs/srv/Trigger` | global | planned; every backend must provide it |
| `/sim/pause` | service | `std_srvs/srv/SetBool` | global | planned; every backend must provide it |

## Backend-private (not part of the contract)

| Name | Backend |
|---|---|
| `/arc/sim/odin1/cloud_gz` | gazebo |
| `/shooter/fire` | gazebo |
| `/referee_system/shoot_info` | gazebo |
| `/referee_system/attack_info` | gazebo |
| `/swerve/{fl,fr,rl,rr}/steer_vel` | gazebo |
| `/swerve/{fl,fr,rl,rr}/wheel` | gazebo |
| `/gimbal/pitch_cmd` | gazebo |
| `/gimbal/yaw_cmd` | gazebo |
| `/aim_target/{x,y,yaw}_cmd` | gazebo |
| `/aim_target/joint_states` | gazebo |
| `/aim_target/{x,y,yaw}_vel` | gazebo |

## Acceptance

Rates are measured against `/clock`, within 15 %:

- `/odin1/cloud_raw`: 10 Hz
- `/odin1/imu`: 400 Hz
- `/robot/odometry`: 50 Hz
- `/joint_states`: 100 Hz

The existing checkers are the contract's acceptance tests, run unchanged against any backend:

| Check | Tool | Covers |
|---|---|---|
| smoke | `arc:simulation/sentry_sim/scripts/smoke_check.py` | /clock, rates, TF tree (fixed or aim gimbal), RTF, use_sim_time |
| odin1_cloud | `arc:simulation/sentry_sim/scripts/check_odin1_cloud.py` | cloud frame, size, range, FOV |
| part2_interfaces | `arc:simulation/sentry_sim/scripts/check_part2_interfaces.py` | cloud layout, odometry frames, stamps, drift |
| robot_target | `arc:simulation/sentry_autoaim_sim/scripts/check_robot_target.py` | opponent plates at 200 Hz, plate layout, Odin1 sees it, detections, aim solutions, spin |
| gt_detections | `arc:simulation/sentry_autoaim_sim/scripts/check_gt_detections.py` | ideal detections match an independent OpenCV projection |
| truth_isolation | `arc:arc_sim/backends/gazebo.py` | production aim nodes subscribe to no truth or validation topic |
| aim_metrics | `arc:arc_sim/checks.py` | the aim metrics CSV of the run has data |
