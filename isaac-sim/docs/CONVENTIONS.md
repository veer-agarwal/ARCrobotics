# Conventions

Frames and units every backend, scenario and check in this repository uses.
A backend that disagrees converts at its own boundary; the contract and the
scenarios never change to suit one simulator.

## Units

- Length: metres.
- Angle: radians.
- Mass: kilograms.

## World frame

The selected frame is the frame of
`simulation/sentry_sim/worlds/arc_arena.sdf`.

- Origin: field centre, on the floor datum.
- +X runs Red to Blue. The field is 12 m in X.
- +Y runs toward the High Ground. The field is 8 m in Y.
- +Z is up.
- Floor top surface is `z = 0.012`.

Other worlds keep their own frame, described in their `.sdf` header and in
`scenarios/worlds.yaml`. `arc_sentry_tournament.sdf` (the ARC 2027 Sentry
Tournament field) uses the same conventions on a 5 x 5 m field: origin at the
field centre, +X Red to Blue, floor top at `z = 0.012`.

Named positions, from the same file:

| Feature | Position |
|---|---|
| Red Starting/Resupply Zone centre | `(-5.25, 0.0)`, faces +X (yaw 0) |
| Blue Starting/Resupply Zone centre | `(5.25, 0.0)`, faces -X (yaw pi) |
| Capture Point, 2 x 2 m | `(0.0, 0.0)` |
| Centre block | `(0.0, -2.8)` |
| High Ground deck | `y = +3.5`, deck top `z = 0.22` |

**Observed:** `sentry_sim/launch/sim.launch.py` already hard-codes
`START_POSES` in this frame. Selecting it keeps every backend's spawn
poses identical.

## Rejected frame

Two other assets use a frame rotated 90 degrees about Z from the selected one.
Do not use them without converting.

- `TR-Simulation-ARCTIC-2026/.../resource/models/field/*.gltf`
- `controls_odin1_nav/ros_ws/src/arc_sim_field_and_camera.zip`
  (`arc_competition_map`; not yet moved here, see docs/MIGRATION.md)

In those assets the field is 8 m in X and 12 m in Y, and the Red zone centre
is `(0, -5.25)`.

Conversion from the rejected frame to the selected frame:

```
x_selected =  y_rejected
y_selected = -x_rejected
z_selected =  z_rejected
```

**Observed:** `arc_arena.sdf` places `long_base_p` at `(3.665, -0.3085)`. The
same part in `2026_ARC_3v3_large_barrier_left.gltf` is centred at
`(0.3085, 3.665)`. The two agree under the conversion above.

**For the ManiSkill backend:** TR-Simulation-ARCTIC-2026 places its field
glTFs in this rejected frame. Its adapter must apply the conversion above, so
scenarios, spawns and the contract stay in the selected frame.

## Robot frame

The Sentry frame is the frame of
`simulation/sentry_sim/urdf/sentry_dims.xacro`.

- Origin: on the ground, directly under the yaw axis.
- +X forward, the gimbal and optical forward direction.
- +Y left.
- +Z up.
- Total envelope: 0.58 x 0.58 x 0.60 m.

This frame already matches ROS. No conversion is needed.

### Links and joints

From `sentry_sim/urdf/sentry.urdf.xacro` with `drive:=swerve` (the default).
Every backend uses these names, so logs, TF and `robot_state_publisher` line up.

| Link | Meaning |
|---|---|
| `base_footprint` | level frame on the ground |
| `turret_link` | one rigid body: chassis, yaw ring and turret frame |
| `pitch_link` | shooter body, revolute about `turret_link` +Y |
| `<m>_steer_link` | swerve steer stage, `m` in `fl`, `fr`, `rl`, `rr` |
| `<m>_wheel_link` | swerve wheel |
| `odin1_link` | Odin1 body; the IMU origin |
| `lidar`, `imu` | Odin1 point-cloud and IMU frames |
| `camera_link` | operator camera body, +X forward |
| `camera_optical` | ROS optical frame: +Z forward, +X right, +Y down |

The nine movable joints, which are exactly the names `/joint_states` must carry
for `robot_state_publisher`:

| Joint | Type | Axis | Limits |
|---|---|---|---|
| `fl_steer_joint`, `fr_steer_joint`, `rl_steer_joint`, `rr_steer_joint` | continuous | Z | none |
| `fl_wheel_joint`, `fr_wheel_joint`, `rl_wheel_joint`, `rr_wheel_joint` | continuous | Y | none |
| `pitch_joint` | revolute | Y | -25 deg (up) to +28 deg (down); positive is nose **down** |

Swerve modules sit at `(+/-0.18, +/-0.18)` with wheel radius 0.065 m.

`base_footprint` and `turret_link` are joined by a **fixed** joint: the chassis
yaw is not tracked and there is **no turret yaw joint**. Only
`sentry.urdf.xacro aim_gimbal:=true`, the auto-aim simulation's mode, adds a
continuous `yaw_joint` between `turret_link` and `pitch_link`. The real robot's
chassis can rotate under its turret; neither model represents that yet.

A scenario selects the tree with its Sentry's `gimbal` field:

| `gimbal` | Launch | Joints | Gimbal TF |
|---|---|---|---|
| `fixed` (default) | `sim.launch.py` | the 9 in the contract | `turret_link -> pitch_link` |
| `tracking` | `combined_sim.launch.py`, `gimbal_mode:=tracking` | + `yaw_joint` | `turret_link -> gimbal_yaw_link -> pitch_link` |

The contract records this as `variants.aim_gimbal`. `smoke_check.py` picks
the matching edges itself when it sees `gimbal_yaw_link`.

## Odometry and the `odom` frame

In non-autonomy scenarios, `/robot/odometry` is ground truth. In Gazebo the `odom` frame **coincides with
the world (arena) frame**. The `OdometryPublisher` plugin publishes the model's
world pose, plus an offset the Sentry does not set. So a Sentry spawned in the
Red zone reads `x = -5.25`, not 0. Any other backend must do the same.

The twist, linear and angular, is in the **body frame** (`child_frame_id`
`base_footprint`): `linear.x` is forward whatever the heading.

Source: gz-sim 8 `OdometryPublisher.cc` (`worldPose(...) * offset`; twist
rotated by the inverse body orientation), and the plugin block in
`sentry.urdf.xacro`, which has no `xyz_offset` or `rpy_offset`.

In `jetson_autonomy`, the explicit Odin output emulator consumes private Gazebo
pose and publishes sensor-origin Odin odometry. Production `planar_robot_frame.py`
then owns planar `/robot/odometry` and the body transforms. `map → odom` is an
identity in this ideal baseline. This tests frame conversion, not physical SLAM.
See [architecture](ARCHITECTURE.md#autonomy-boundary) for the isolated TF path.

## Odin1 frames

`odin1_link` is the IMU origin. Its mount on `turret_link` must equal
`odin1.body_to_imu` in `config/deployments/shanghai_sentry.yaml`; a test in
`sentry_sim` enforces that.

`imu -> lidar` defaults to the Odin1 firmware 0.13.1 **nominal** extrinsic:
xyz (-0.02810, 0.02410, 0.03456) m, rpy (0.01653, 0.00414, 0.00951) rad. It is
the vendor default, not the factory calibration of our unit. `imu` sits at the
`odin1_link` origin, so `odin1_link -> lidar` (the xacro's `lidar_xyz` /
`lidar_rpy`) is exactly `imu -> lidar`. On a Jetson with the driver running,
read the unit's own value with `ros2 run tf2_ros tf2_echo imu lidar` and pass it
as `lidar_xyz` / `lidar_rpy`.

## Cameras

There are two cameras, and they are kept apart on purpose.
`sentry.urdf.xacro` says not to unify them until the real Basler calibration is
measured.

| | Operator camera | Auto-aim camera |
|---|---|---|
| Purpose | first-person view, bags | what the aim stack sees |
| Defined in | `sentry.urdf.xacro` (`camera_hfov`, `camera_width`, `camera_height`) | `sentry_autoaim_sim/config/camera.yaml` |
| Topics | `/camera/image`, `/camera/camera_info` | `/image_raw`, `/camera_info` |
| Frame | `camera_optical` | `camera_optical_frame` |
| Mount | `pitch_link` at `xyz="0.05 0 0.06"`; pitches with the gimbal | today, with `camera_mode:=gazebo`, a fixed camera in the world (static `odom -> aim_camera_link`), not on the robot |
| Image | 640 x 480 at 30 Hz | 640 x 480 |
| Field of view | 1.2 rad, 68.8 deg horizontal | 79.2 deg horizontal |
| Intrinsics | `fx = fy = 467.7`, `cx = 320`, `cy = 240` | `fx = fy = 386.8`, `cx = 320`, `cy = 240` |
| Clip | 0.45 m to 30 m | Near clip past the gimbal's CAD shell, which the camera link sits inside |

The operator camera's intrinsics follow from its field of view:
`fx = width / (2 tan(hfov / 2)) = 320 / tan(0.6) = 467.7`.

`camera_optical` is `camera_link` rotated `rpy="-pi/2 0 -pi/2"`. A renderer
whose camera looks down its own -Z with +Y up (USD, for example) needs a
different rotation from one that looks down +Z with +Y down. Check it against
an image, not by inspection.

Neither camera is a calibration of the real Basler `a2A1920-160ucBAS`
(1920 x 1200).

## Armor-plate frame

From `sentry_sim/models/armor_plate/model.sdf`, which follows the
`CV_Detection` plate convention. Every backend that renders or reports a plate
uses it.

- Origin: the centre of the plate's **front face**.
- +X right, toward the right light bar as the camera sees it.
- +Y **down**.
- +Z **into** the robot, behind the face.
- The four face corners lie at `z = 0`: `(+/-0.070, +/-0.0625, 0)`.

Small armor geometry:

| Part | Size |
|---|---|
| Plate body | 0.140 wide x 0.125 tall x 0.010 thick |
| Light bars (2) | 0.010 x 0.055, centres 0.135 apart |
| PnP keypoints (bar centre lines) | `(+/-0.0675, +/-0.0275, 0)` |

Mount: because +Y is down, the plate is mounted with roll -90 deg, then yaw
(direction of +Z into the robot) - 90 deg; that is
`rpy = (-pi/2, 0, yaw_into - pi/2)`. A plate on a body's +X face therefore
uses `(-pi/2, 0, pi/2)`.

`sentry_autoaim_sim`'s target strips the plate's collisions on purpose, so the
auto-aim target cannot touch anything. An opponent that must be hit by
projectiles needs them back.

## Porting the Sentry to a non-Gazebo backend

`sentry.urdf.xacro` mixes the robot with Gazebo-only elements. A ManiSkill (or
any other) backend strips these and provides the contract equivalent:

| Gazebo element | What it does | Contract equivalent the backend provides |
|---|---|---|
| `JointController` on each steer and wheel joint (`/swerve/<m>/steer_vel`, `/swerve/<m>/wheel`) | velocity commands from `swerve_controller.py` | a virtual chassis MCU that takes `/cmd_vel` |
| `JointPositionController` on `pitch_joint` (`/gimbal/pitch_cmd`) | gimbal pitch PID | a virtual gimbal board: `aim_solution` in, `gimbal/attitude` out |
| `JointStatePublisher` | `/joint_states`, 100 Hz | `/joint_states` with the nine joint names above |
| `OdometryPublisher` | world pose and body twist, `odom -> base_footprint` TF, 50 Hz | the same, with the same frame semantics (see "Odometry") |
| `<sensor type="gpu_lidar">`, `<sensor type="imu">` | Odin1 cloud and IMU | `/odin1/cloud_raw` 10 Hz (through `odin1_cloud_relay.py`, Odin1 driver field layout), `/odin1/imu` 400 Hz, in frames `lidar` and `imu` |
| `<sensor type="camera">` | operator camera | `/camera/image` and `/camera/camera_info` with the intrinsics above |
| `<mu1>`, `<mu2>`, `<fdir1>`, `<slip1>`, `<slip2>` | tyre friction and slip | the backend's own friction materials; `wheel_mu` 1.0, body 0.2 |
| `<selfCollide>false</selfCollide>` | wheels may overlap the chassis | disable self-collision (see below) |
| SDF `<plane>` ground | infinite floor | `arc_arena.sdf`'s floor box already covers the field |

Keep the link and joint names, and keep the collision geometry: it is already
boxes and cylinders. The CAD meshes are visual only.

## PhysX-based backends (SAPIEN, ManiSkill)

SAPIEN, under ManiSkill, is built on NVIDIA PhysX. These notes come from the
Isaac Sim prototype, which also uses PhysX. **They are measured there, not yet
in SAPIEN.**

- **Wheels.** PhysX has no built-in cylinder shape; a cylinder collider is
  approximated, for example by a faceted convex hull. Spawned on the floor with
  no command, cylinder wheel colliders gave the Sentry an uncommanded 14 to 24
  degree yaw while settling. Sphere colliders of the same radius, with
  cylinder visuals, held `(-5.250, 0.000, 0.0120)` and 0.00 degrees of roll,
  pitch and yaw. The cost is a point contact; the four wheels at
  `(+/-0.18, +/-0.18)` carry the roll moment instead. Try spheres first.
- **Self-collision.** The wheels overlap the chassis box by 20 mm, as on the
  real robot, and `turret_link` is the wheel's grandparent, not its parent. So
  PhysX collides them unless self-collision is off for the articulation, and the
  robot jams on spawn.
- **Spawn height.** Spawn the root about 1 mm above the floor (`z = 0.013`).
  A higher drop adds a contact impulse that yaws the robot before it settles.
- **Drivetrains.** Only `swerve` ports directly. `mecanum` and `xdrive` model
  their rollers as direction-dependent tyre friction (`fdir1`): `mecanum` along
  a roller direction fixed in the **body** frame (`build_model.py` writes it
  with `gz:expressed_in="base_footprint"`), `xdrive` along the wheel axle.
  PhysX materials have no direction-dependent friction, so those drivetrains
  need modelled rollers or a different contact model in a PhysX backend.

## Robot namespaces

See [contract/CONTRACT.md](../contract/CONTRACT.md), "Namespaces". In short:
robot id `<team>_<type>[_<n>]`, e.g. `red_sentry`; per-robot topics become
`/<robot_id>/<name>`; one global `/tf` with frames prefixed `<robot_id>/`;
`map`, `world`, `/clock` and referee topics are shared. One robot means no
namespace at all, so names are exactly today's. The four-plate opponent does
not count: it has no stack, and its `/aim_target/*` topics are global, so a
Sentry plus an opponent is single-robot mode.

Not namespaced yet: Gazebo-side topics in the robot description, TF frame
prefixes, and `/aim_target/*`. So one Sentry and at most one opponent run
today.

## Ground truth comes first

Every stage is first validated against simulator truth, then swapped for the
real component: odometry truth, then Odin localization; the ground-truth
detector, then the real detector; fixed referee values, then a live referee.
Truth topics have `role: truth` in the contract, and scores of the stack
against truth (`/aim/*`) `role: validation`. Production nodes must not
subscribe to either outside a validation scenario; `./arc check --live`
checks this for the auto-aim nodes. The one current exception,
`/robot/odometry`, is recorded in the contract. `detector/armors` is the
production detector's topic, but in simulation it is idealized (computed from
truth); CURRENT_STATUS.md lists every idealized input.
