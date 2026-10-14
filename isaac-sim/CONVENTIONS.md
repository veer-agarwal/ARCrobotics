# Isaac Sim Conventions

This file fixes the frames, units, and names for every asset and script in
this repository. Read it before you add an asset or a script.

The repository holds three representations of the 2026 ARC 3v3 field. Two of
them disagree with the third by 90 degrees about Z. This file selects one.

## Units

- Length: metres.
- Angle: radians.
- Mass: kilograms.
- USD stage `metersPerUnit` is 1.0.
- USD stage `upAxis` is Z.

Isaac Sim defaults a new stage to centimetres. Every asset builder sets `metersPerUnit` to 1.0 explicitly. Do not rely on the default.

## World frame

The selected frame is the frame of
`sentry_sim/worlds/arc_arena.sdf` in `controls_odin1_nav`.

- Origin: field centre, on the floor datum.
- +X runs Red to Blue. The field is 12 m in X.
- +Y runs toward the High Ground. The field is 8 m in Y.
- +Z is up.
- Floor top surface is `z = 0.012`.

Named positions, from the same file:

| Feature | Position |
|---|---|
| Red Starting/Resupply Zone centre | `(-5.25, 0.0)`, faces +X (yaw 0) |
| Blue Starting/Resupply Zone centre | `(5.25, 0.0)`, faces -X (yaw pi) |
| Capture Point, 2 x 2 m | `(0.0, 0.0)` |
| Centre block | `(0.0, -2.8)` |
| High Ground deck | `y = +3.5`, deck top `z = 0.22` |

**Observed:** `sentry_sim/launch/sim.launch.py` already hard-codes
`START_POSES` in this frame. Selecting it keeps the Gazebo and Isaac spawn
poses identical.

## Rejected frame

Two other assets use a frame rotated 90 degrees about Z from the selected one.
Do not use them without converting.

- `TR-Simulation-ARCTIC-2026/.../resource/models/field/*.gltf`
- `controls_odin1_nav/ros_ws/src/arc_sim_field_and_camera.zip`
  (`arc_competition_map`)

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

## Robot frame

The Sentry frame is the frame of
`sentry_sim/urdf/sentry_dims.xacro` in `controls_odin1_nav`.

- Origin: on the ground, directly under the yaw axis.
- +X forward, the gimbal and optical forward direction.
- +Y left.
- +Z up.
- Total envelope: 0.58 x 0.58 x 0.60 m.

This frame already matches ROS and Isaac. No conversion is needed.

### Link names

The prototype keeps the Gazebo link names so that logs and future ROS
integration line up:

| Link | Meaning |
|---|---|
| `base_footprint` | level frame on the ground |
| `turret_link` | the rigid body: chassis, yaw ring, and turret frame |
| `pitch_link` | shooter body, revolute about `turret_link` +Y |
| `<m>_steer_link` | swerve steer stage, `m` in `fl`, `fr`, `rl`, `rr` |
| `<m>_wheel_link` | swerve wheel, continuous about steer-stage +Y |
| `camera_link` | RGB camera body, +X forward |
| `camera_optical` | ROS optical frame: +Z forward, +X right, +Y down |
| `odin1_link` | Odin1 body and IMU datum, fixed to `turret_link`; does not pitch |
| `lidar`, `imu` | Odin1 sensor frames; Xforms nested in `odin1_link`, not rigid bodies |

### Odin1

The Odin1 is `odin1.urdf.xacro` with the mount from `sentry_dims.xacro`
(`odin1_*`), which equals `odin1.body_to_imu` in
`config/deployments/shanghai_sentry.yaml`. `arc_isaac/sources/odin1_model.py`
reads both; `tests/unit/test_odin1.py` checks the mount against the
deployment file, as `test_odin1_mount.py` does on the Gazebo side.

- `odin1_link` is a rigid link of 0.28 kg with the URDF box collider. The
  `odin1_adapter` bracket is a collider on `turret_link`, as in the URDF.
- The mount is rotated, so the fixed joint carries it as `localRot0`. PhysX
  places articulation links from the joint frames, not from their xforms.
- `lidar` and `imu` are frames only. They carry the sensor prims;
  `robot_state_publisher` publishes their TF from the xacro.
- The lidar ray grid is Gazebo's: 240 x 180 rays with the field-of-view edges
  included, a step of 120 / 239 degrees. `arc_isaac/sensors/odin1_grid.py`.

**Observed:** `base_footprint` and `turret_link` are joined by a **fixed**
joint. The chassis yaw is not tracked, and there is no gimbal yaw joint unless
`sentry.urdf.xacro` is built with `aim_gimbal:=true`. The prototype does not
use that argument, so the Sentry has no independent turret yaw.

### Camera frame

The camera is the one `sentry.urdf.xacro` defines and Gazebo publishes on
`/camera/image`. `arc_isaac/sources/camera_model.py` reads it.

- Mount: on `pitch_link` at `xyz="0.05 0 0.06"`. The sensor looks along
  `camera_link` +X. `camera_optical` is `camera_link` rotated
  `rpy="-pi/2 0 -pi/2"`.
- Image: 640 x 480 at 30 Hz.
- Field of view: 1.2 rad horizontal, 68.8 degrees.
- Intrinsics: `fx = fy = width / (2 tan(hfov / 2)) = 467.7`, `cx = 320`,
  `cy = 240`.
- Clip: 0.05 m to 30 m.

This is **not** `sentry_autoaim_sim/config/camera.yaml`. That file is the
auto-aim solver's camera, 79.2 degrees with `fx = 386.8`. The robot description
keeps the two apart on purpose and says not to unify them until the real
Basler calibration is measured. Parity with Gazebo's `/camera/image` means the
1.2 rad camera. The auto-aim camera belongs to Phase 2.

## Opponent frame

The opponent is outside Phase 1. It is parked in `experimental/opponent/`.

The opponent is a box chassis carrying one armor plate.

- Chassis: 0.40 x 0.40 x 0.15 m, from
  `sentry_autoaim_sim/target_model.py`
  `CHASSIS_SIZE`.
- Plate front face sits at `+x = CHASSIS_SIZE[0] / 2 + 0.012` in the chassis
  frame, facing chassis +X.

The armor plate's own frame follows the `CV_Detection` convention in
`sentry_sim/models/armor_plate/model.sdf`:
origin at the centre of the plate **front face**, +X right, +Y **down**, +Z
into the robot. The four face corners lie at `z = 0`.

**Observed:** `target_model.prepare_plate_model` strips every `<collision>`
from the plate because the auto-aim target must not collide. The Isaac
prototype keeps collisions. Do not copy that strip.

## Physics

Primitive collision only. No mesh collision, no convex decomposition.

- Every Sentry collider is a `Cube` or a `Cylinder`.
- Every arena collider is a `Cube`.
- The arena is static. Set `PhysicsCollisionAPI` without `RigidBodyAPI`.

Rationale: `sentry.urdf.xacro` already emits box and cylinder collisions for
every link and uses CAD meshes for visuals only. The prototype keeps that
split and drops the visual meshes.

### Wheels collide as spheres

PhysX has no native cylinder collider. It approximates one with a faceted
convex hull. On a 15 kg robot carried by four 65 mm wheels that costs real
stability.

**Observed**, spawning the Sentry on the floor and applying no command:

| Wheel collider | Result after 6 s |
|---|---|
| Cylinder | yaws 14 to 24 degrees with no command; roll spikes to 4 degrees |
| Sphere | holds (-5.250, 0.000, 0.0120), roll/pitch/yaw all 0.00 degrees |

So each wheel carries a cylinder **visual** and an invisible sphere
**collider** of the same radius. The cost is a point contact with no width, so
one wheel cannot resist a roll moment; the four wheels at (+/-0.18, +/-0.18)
carry it instead. Rebuild with `--wheel-collider cylinder` to compare.

### PhysX articulation tuning is applied at runtime

`PhysxArticulationAPI` registers with the USD schema registry only once an
extension host is running, so the asset builders cannot apply it. The solver
iteration counts and `enabledSelfCollisions = false` are set in
`arc_isaac/scene.py` instead.

This matters: the wheels overlap the chassis box by 20 mm, exactly as on the
real robot, and `turret_link` is the wheel's grandparent rather than its
parent, so PhysX collides them unless self-collision is off. An asset loaded
without that runtime step jams on spawn.

### Fixed-axis RPY in USD

`Gf.Rotation` composes in **row-vector** order: `A * B` applies A first, then
B. That is the reverse of the matrix product `R = Rz Ry Rx` that SDF `<pose>`
and URDF `<origin rpy>` mean. The builders therefore do not compose `Gf.Rotation` at all. They call
`arc_isaac.rotation.rpy_to_quat`, which is plain Python and unit-tested.
If you must compose in Gf, write the factors roll, pitch, yaw:

```python
Gf.Rotation(X, roll) * Gf.Rotation(Y, pitch) * Gf.Rotation(Z, yaw)
```

Writing the factors in matrix order silently produces a different rotation
whenever two or more angles are non-zero. A single-axis rotation such as an
arena ramp is identical either way, so the simplest case does not catch it.
The armor plate mount `(-pi/2, 0, pi/2)` and `camera_optical`'s
`(-pi/2, 0, -pi/2)` are both affected.

### Deliberate simplifications

The prototype omits these on purpose. Record a decision before adding one.

- The 108 bumpy-road tiles. They are 7 mm proud and chatter against the 65 mm
  wheels at the default step. Visual only, or omitted.
- The 25 visual markers, the zone decals, and the capture-point decal.
- The 119 CAD visual meshes, about 909k triangles.
- The mecanum and xdrive drivetrains. They need an anisotropic friction
  direction (`fdir1`) fixed in the body frame. PhysX has no equivalent, so
  only `swerve` ports.

## Gazebo constructs that do not port

Strip these when converting a URDF for Isaac:

- Every `<gazebo>` element: `JointController`,
  `JointPositionController`, `JointStatePublisher`, `OdometryPublisher`.
- Every `<sensor>` element: `camera`, `gpu_lidar`, `imu`.
- Surface tags: `mu1`, `mu2`, `fdir1`, `slip1`, `slip2`, `selfCollide`.
- SDF `<plane>` ground geometry.

## Reuse rule

Do not copy physics or kinematics code into this repository. Import it.

| Module | Path | Why it is safe to import |
|---|---|---|
| `swerve_kinematics` | `sentry_sim/sentry_sim/` | Pure Python. Imports only `math`. |
| `geometry.Trajectory` | `sentry_autoaim_sim/sentry_autoaim_sim/` | Pure NumPy. No ROS, no Gazebo. |

`arc_isaac.paths.add_gazebo_packages_to_path()` puts both on `sys.path`.
Every file read from `controls_odin1_nav` is listed in `arc_isaac/paths.py` and
hashed in `sources.lock`.

## Build time and run time

Reading `controls_odin1_nav` happens at **build time** only. A run uses the
committed files under `assets/`: the USD, and `sentry_params.json` for the
dimensions and the camera. So the simulation starts with no sibling checkout.

Do not call `paths.source()` from `arc_isaac/scene.py`, `arc_isaac/params.py`,
or anything a run imports. Add the value to
`arc_isaac/assets/build_params.py` instead. A unit test enforces this.

The one exception is `--drive demo`, which imports the swerve kinematics from
the sibling and holds the robot still when it is absent.
Copying them would fork the kinematics and the trajectory definitions.

## Do not change Gazebo behaviour

This repository reads `controls_odin1_nav`. It does not write it. Do not edit `sentry_sim` or `sentry_autoaim_sim` to suit Isaac. If a
shared value must change, change it in `sentry_dims.xacro` and let both
simulators read the new value.

## Simulation time

`SimulationContext.step(render=True)` advances by `rendering_dt`, which is
several physics substeps when `physics_dt` is smaller. Read
`context.current_time`. Do not compute time as `step * physics_dt`: with
physics at 120 Hz and rendering at 60 Hz that undercounts by half, and every
scripted motion and published rate is then wrong by the same factor.

## One robot now, more later

Phase 1 has one Sentry. Prim paths and topic names take a `namespace`, which
is empty today. Do not hard-code `/World/sentry` or a bare topic name outside
`arc_isaac/scene.py` and `arc_isaac/ros/contract.py`.
