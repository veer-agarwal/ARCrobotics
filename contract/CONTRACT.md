# Simulator-to-Stack Contract

<!-- Generated from contract/interfaces.yaml by `./arc contract doc`. Do not edit by hand. -->

This is the interface every simulator backend must present and the robot stack may rely on. It sits at the real robot's hardware boundary: `/cmd_vel` into the chassis, `aim_solution` into the gimbal board, and sensors and state out. Anything behind those boards is private to a backend.

ROS 2 Humble, default domain 42, `use_sim_time: true` on every node, time from `/clock`.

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
| `/odin1/cloud_raw` | `sensor_msgs/msg/PointCloud2` | robot | lidar | 15 | FLOAT32 x/y/z; at most 240 x 180 points; 120 x 90 deg; 0.20-30 m; non-finite out of range. imu -> lidar is the identity transform (the real factory extrinsic is not in Git). |
| `/odin1/imu` | `sensor_msgs/msg/Imu` | robot | imu | 200 |  |
| `gimbal/attitude` | `cv_auto_aim_interfaces/msg/GimbalAttitude` | robot | gimbal_inertial | 100 |  |
| `/image_raw` | `sensor_msgs/msg/Image` | robot | camera_optical_frame |  | Aim camera (sentry_autoaim_sim/config/camera.yaml): 640 x 480, 79.2 deg, fx = fy = 386.8. Not the operator camera. The production detector reads the Basler or RealSense directly, not this topic; a ROS-image input for the detector is a known gap. |
| `/camera_info` | `sensor_msgs/msg/CameraInfo` | robot | camera_optical_frame |  |  |

## State: robot to stack

| Topic | Type | Scope | Frame | Rate (Hz) | Notes |
|---|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | global |  |  |  |
| `/joint_states` | `sensor_msgs/msg/JointState` | robot |  | 100 | Must carry the joint names below; robot_state_publisher builds the TF tree below base_footprint from them and the robot description. |
| `/tf` | `tf2_msgs/msg/TFMessage` | global |  |  | global; per-robot frames are prefixed in multi-robot mode |
| `/mission/state` | `std_msgs/msg/String` | robot |  |  |  |

## Ground truth: simulator only

| Topic | Type | Scope | Frame | Rate (Hz) | Notes |
|---|---|---|---|---|---|
| `/robot/odometry` | `nav_msgs/msg/Odometry` | robot | odom -> base_footprint | 50 | Ground truth today, and Nav2 consumes it (odom_topic). The pose is the WORLD pose: the odom frame coincides with the arena frame (Gazebo's OdometryPublisher adds no offset), so a Red-zone spawn reads x = -5.25. The twist, linear and angular, is in the body frame (child_frame_id base_footprint). The real robot gets odometry from Odin localization instead; truth moves to /sim/truth/odometry once a simulated localization path exists. |
| `/sim/armor_truth` | `vision_msgs/msg/Detection3DArray` | global |  |  |  |
| `/aim_target/plate_pose` | `nav_msgs/msg/Odometry` | global |  |  |  |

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
| `/referee_sim/set_game_status` | `rm_decision_interfaces/msg/GameStatus` | global |  |  |  |
| `/referee_sim/set_robot_status` | `rm_decision_interfaces/msg/RobotStatus` | global |  |  |  |

Production nodes must not subscribe to a truth topic outside a validation scenario. `/robot/odometry` is the one current exception: Nav2 consumes it because no simulated localization exists yet.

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
| `/swerve/{fl,fr,rl,rr}/steer_vel` | gazebo |
| `/swerve/{fl,fr,rl,rr}/wheel` | gazebo |
| `/gimbal/pitch_cmd` | gazebo |
| `/gimbal/yaw_cmd` | gazebo |
| `/aim_target/{x,y,yaw}_cmd` | gazebo |
| `/aim_target/joint_states` | gazebo |

## Acceptance

Rates are measured against `/clock`, within 15 %:

- `/odin1/cloud_raw`: 15 Hz
- `/odin1/imu`: 200 Hz
- `/robot/odometry`: 50 Hz
- `/joint_states`: 100 Hz

The existing checkers are the contract's acceptance tests, run unchanged against any backend:

| Check | Tool | Covers |
|---|---|---|
| smoke | `controls_odin1_nav:scripts/smoke_test.sh` | /clock, rates, TF tree, RTF, use_sim_time |
| odin1_cloud | `controls_odin1_nav:ros_ws/src/sentry_sim/scripts/check_odin1_cloud.py` | cloud frame, size, range, FOV |
| part2_interfaces | `controls_odin1_nav:ros_ws/src/sentry_sim/scripts/check_part2_interfaces.py` | cloud layout, odometry frames, stamps, drift |
