# ROS Interface Contract

Phase 1 succeeds when the existing Gazebo checkers pass against Isaac Sim
without change. This file states what that requires. The machine-readable copy
is [`arc_isaac/ros/contract.py`](arc_isaac/ros/contract.py);
`tests/unit/test_contract.py` checks it against the live Gazebo bridge table.

## Where the boundary is

The Gazebo simulation meets the robot stack at one table:
`controls_odin1_nav/ros_ws/src/sentry_sim/config/gazebo_bridge.yaml`.
Isaac reproduces that table at the same place.

`/cmd_vel` is not in it. Gazebo never receives `/cmd_vel`:
`swerve_controller.py` turns it into per-joint rates. Because Isaac takes the
same per-joint topics, these run **unchanged** against Isaac:

- `swerve_controller.py`, `wheel_odometry.py`, `robot_state_publisher`
- `smoke_check.py`, `check_odin1_cloud.py`, `check_part2_interfaces.py`

## Isaac subscribes

| Topic | Type | Meaning | Status |
|---|---|---|---|
| `/swerve/{fl,fr,rl,rr}/steer_vel` | `std_msgs/msg/Float64` | steer joint rate, rad/s | todo |
| `/swerve/{fl,fr,rl,rr}/wheel` | `std_msgs/msg/Float64` | wheel joint rate, rad/s | todo |
| `/gimbal/pitch_cmd` | `std_msgs/msg/Float64` | pitch angle, rad, positive nose down | todo |

## Isaac publishes

| Topic | Type | Frame | Rate | Status |
|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | | every step | todo |
| `/joint_states` | `sensor_msgs/msg/JointState` | | 100 Hz | todo |
| `/robot/odometry` | `nav_msgs/msg/Odometry` | `odom` to `base_footprint` | 50 Hz | todo |
| `/tf` | `tf2_msgs/msg/TFMessage` | `odom` to `base_footprint` only | 50 Hz | todo |
| `/odin1/cloud_raw` | `sensor_msgs/msg/PointCloud2` | `lidar` | 15 Hz | todo |
| `/odin1/imu` | `sensor_msgs/msg/Imu` | `imu` | 200 Hz | todo |
| `/camera/image` | `sensor_msgs/msg/Image` | `camera_optical` | 30 Hz | todo |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | `camera_optical` | 30 Hz | todo |

Status is `todo`, `done`, or `verified`. `verified` means the Gazebo checker
for that row passed against Isaac.

## What the checkers test

**Time.** Rates are measured against `/clock`, not wall time, within 15 %.
Every node must have `use_sim_time: true`. `smoke_check.py` requires a
real-time factor of at least 0.8 by default.

**TF.** The expected tree is

```text
odom -> base_footprint -> turret_link -> pitch_link
                          turret_link -> odin1_link -> lidar
                                         odin1_link -> imu
```

Isaac publishes only `odom -> base_footprint`. `robot_state_publisher`
publishes the rest from the same xacro and `/joint_states`, so the tree
matches by construction. `launch/companions.launch.py` starts it, with
`swerve_controller.py` and `wheel_odometry.py`, exactly as `sim.launch.py`
does beside Gazebo.

## Running the checkers

```bash
scripts/run_parity.sh                   # against Isaac: starts the companions
scripts/run_parity.sh --no-companions   # against Gazebo, which starts its own
```

It runs `smoke_check.py`, `check_odin1_cloud.py` and
`check_part2_interfaces.py` unchanged from `controls_odin1_nav` and prints
`PARITY PASSED` or `PARITY FAILED`. Against a headless Gazebo run it passes:
16/16 smoke checks at a real-time factor of 0.99, the cloud check, and the
Part 2 check.

**Odometry.** Ground truth, three-dimensional, so it tilts on ramps. The
origin is the spawn pose. Twist is in the body frame. Stamps strictly
increase. When stopped: drift at most 0.02 m and 0.03 rad, twist at most
0.02 m/s and 0.02 rad/s. Forward is +body X, sideways is +body Y, turn is
+yaw.

**Cloud.** Frame `lidar`. Scalar FLOAT32 `x`, `y`, `z`. At most
240 x 180 = 43,200 points. 120 x 90 degrees, 0.5 degree resolution,
0.20 m to 30 m, Gaussian range noise with sigma 0.03 m. Returns outside the
range limits are non-finite points. The mount equals `odin1.body_to_imu` in
`config/deployments/shanghai_sentry.yaml`. `imu -> lidar` is identity, because
the factory extrinsic is not in Git.

**Camera.** 640 x 480, 1.2 rad horizontal field of view, so `CameraInfo`
reports `fx = fy = 467.7`, `cx = 320`, `cy = 240`. This is the operator camera
in `sentry.urdf.xacro`, not the 79.2 degree auto-aim solver camera in
`camera.yaml`.

**Joint states.** Names match the Gazebo model: `{fl,fr,rl,rr}_steer_joint`,
`{fl,fr,rl,rr}_wheel_joint`, `pitch_joint`.

## Middleware

ROS 2 Humble, `ROS_DOMAIN_ID=42`, matching `compose.sim.yaml`. Isaac Sim 6.1.0
bundles Humble and Jazzy libraries under `exts/isaacsim.ros2.core/`.

## Not reproduced

- The `mecanum` and `xdrive` drivetrains. They need a friction direction fixed
  in the body frame (`fdir1`), which PhysX cannot express.
- The Gazebo GUI chase camera and lite-rendering world rewriting.
- Independent turret yaw. The Gazebo model fixes `base_footprint` to
  `turret_link` unless built with `aim_gimbal:=true`.

## Known differences from the real robot

These are inherited from the Gazebo simulation, not introduced here:

- The real Odin driver owns `odom -> imu -> lidar`. The simulation publishes
  ground-truth `odom -> base_footprint` instead.
- Navigation configs have `use_sim_time: false`.
- Topics are not namespaced for more than one robot.
