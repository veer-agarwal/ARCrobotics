# sentry_autoaim_sim

Run this package through `./arc` from the repository root. See [Quickstart](../../QUICKSTART.md)
for setup and [Current status](../../CURRENT_STATUS.md) for verification. Low-level
ROS commands below are for the built ArcSim container, not a second host workspace.

Auto-aim simulation for the Sentry. It runs CV_Detection's **real** tracker, processor and aim
solver (unchanged C++ nodes, the same parameters as the robot) against a moving armor-plate target
in Gazebo, with ideal detections and the Type C gimbal control emulated, and scores every run.

The standalone plate target is a chassis box carrying one `armor_plate` (sentry_sim/models/armor_plate, CV_Detection's
plate frame: x right, y down, +z into the robot) starting at the capture point of the ARC 2026 field.
`scripts/check_plate_frame.py` checks the plate in the camera frame against CV_Detection's PnP corners.

The ground-truth detector reads the plate pose from Gazebo and publishes a detection only when the
plate passes the gate: within `max_range_m`, facing the camera within `max_view_angle_deg`, all four
light-bar keypoints inside the image, and no arena collision box on the line of sight. Otherwise it
publishes nothing, like a real detector that lost the target. Lens and gate are one block,
`config/camera.yaml` (640 x 480, fx = fy = 386.8: the solver's 79.2 deg FOV; not yet the Basler's real
calibration). `scripts/check_gt_detections.py` compares published corners with cv2.projectPoints.
ArcSim selects the Gazebo partition `arc_<ROS_DOMAIN_ID>`; diagnostic tools must use the running container’s partition.

> **What this validates, and what it does not.** Until the simulated gimbal is fitted to a logged
> run of the real Sentry, the simulation validates the aiming *logic*: frames, signs, units,
> timing, convergence, limits and how parameters change behaviour relative to each other. It does
> **not** produce final gain values. The motor loops are a first-order lag with an assumed 35 ms time
> constant, and which Type C firmware the Sentry runs is not yet confirmed (see Firmware below).

```
aim_target_driver --> Gazebo target joints
gt_armor_detector  --> detector/armors --> armor_tracker_node --> armor_processor_node --> aim_solver_node
aim_solver_node    --> aim_solution --> typec_gimbal_emulator --> Gazebo gimbal yaw/pitch, gimbal/attitude
aim_metrics        --> /aim/markers, /aim/error, /aim/command_error, /aim/hit, CSV files
```

## Run it

```bash
./arc up scenarios/sentry_vs_opponent.yaml --drive
./arc control  # attach to an already running world
./arc down
```

The dashboard supplies Browser WASD, gamepad, Fire and Gazebo/POV views. Stable
sources come from `arc.repos`; Local Development selects the existing Controls
checkout. Do not use the original Controls shell launchers in this repository.
Those are retained only as the separate fallback described in
[MIGRATION.md](../../docs/MIGRATION.md).

The combined launch shares the Sentry, world and clock. Main practice selects
production serial chassis and gimbal adapters; other presets can use direct ROS
baselines. `/aim/hit` is analytical scoring, independent of optional physical
RMOSS projectile contacts.

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `gimbal_mode` | fixed | `fixed` (camera does not move; tracker/predictor only) or `tracking` (gimbal emulation) |
| `trajectory` | static | `static`, `constant` (triangle wave at `speed`, `+-amplitude`), `strafe` (sinusoid, `amplitude`, `frequency` Hz), `circle` (radius `amplitude`, `frequency` rev/s), `spin` (spinning top), `keyboard` (manual: `drive-target` or the controller). Also settable while the simulation runs, as is `paused`: see "One controller" above |
| `team` | red | `red` or `blue`: the Sentry's side; the target's light bars take the enemy colour |
| `camera_standoff` | -2.0 | world x of the Sentry camera on the red side (mirrored for blue). From the Red Starting Zone (`-5.2`) the field walls hide the capture point |
| `plate_height` | 0.192 | world z of the target plate centre (0.18 m above the 0.012 m floor top; the Sentry's armor band is 0.11-0.25 m) |
| `camera_pose` | from `team` and `camera_standoff` | `'x y z yaw'` of the camera in the world (zero pitch and roll); shared by the detector, the metrics and the Gazebo camera |
| `target_offset_x`, `target_offset_y` | 0, 0 | world offset of the target's whole trajectory |
| `speed`, `amplitude`, `frequency`, `spin_rate` | 1.0 m/s; per trajectory | defaults sized for camera_standoff -2.0: `constant` and `strafe` +-1.3 m lateral (strafe 0.5 Hz), `circle` 0.8 m radius through the start point (0.25 rev/s), `spin` 6 rad/s. With the 79.2 deg FOV the view is 3.31 m wide at 2 m, so +-1.3 m keeps the plate 0.25 m inside the image; every default stays >= 0.53 m from walls and blocks. The launch logs each run's envelope |
| `target_speed_scale` | 0.5 | multiplies speed, frequency and spin rate: same shapes, slower |
| `camera_mode` | none | `gazebo`: a rendered camera at `camera_pose` on `/image_raw` + `/camera_info` (fixed mode only) |
| `aim_params` | `yolo_cpp/config/aim_params.yaml` | the CV_Detection parameters under test |
| `aim_set` | | overrides, `"aim_solver_node.actuator_delay_s=0.1 armor_tracker_node.velocity_filter_tau_s=0.05"` |
| `firmware_variant` | accel_limited | `accel_limited` or `rate_limited`, see Firmware |
| `plant_tau_s` | 0.035 | motor-loop time constant (uncalibrated) |
| `detector_rate`, `latency_s`, `position_noise_m`, `angle_noise_deg`, `dropout` | 100 Hz, 0, 0, 0, 0 | detection degradation; 0 = ideal |
| `duration_s`, `log_dir`, `run_label` | 0 (until Ctrl+C), `~/sentry_autoaim_runs`, | run length and output |
| `world`, `headless`, `rviz` | arc_arena, false, true | scene |
| `standalone` | true | false: a master launch owns the Gazebo world, the robot spawn, `robot_state_publisher`, `/clock` and RViz (passed down to `sim.launch.py`). Nothing spawns the Sentry then |
| `enable_autoaim` | true | false: the scene only (Gazebo, the target, its driver, the bridge, the armor truth). No detector, no CV_Detection nodes, no emulator, no scoring, and no CV_Detection build needed |
| `detection_source` | ideal | `ideal`: the ground-truth detector. `rendered`: also spawn the Gazebo camera with its CameraInfo (as `camera_mode:=gazebo`), for developing a rendered-image detector; detections still come from the ground-truth detector |
| `armor_truth` | auto | publish exact armor-panel poses on `/sim/armor_truth`. auto: on when `vision_msgs` is installed |
| `truth_eval` | auto | measure the aim solution against that truth (`/aim/truth_error` and a log summary). auto: on with `armor_truth` and the aim stack |
| `target` | plate | `plate`: the chassis box with one armor plate. `robot`: robot 2, the solid four-plate opponent (see Robot 2) |
| `start`, `x`, `y`, `yaw` | auto | where the Sentry spawns. `auto`: the layout above (`camera_standoff`). `red`, `blue`, `custom` (with `x y yaw`): `sim.launch.py`'s spawns, as a nav run uses. The target still starts at the capture point and `camera_pose` follows the camera mount |
| `with_camera`, `enable_camera`, `enable_lidar`, `foxglove`, `record`, `bag_dir`, `physics_step`, `real_time_factor`, `control_rate`, `kill_stale`, `chase` | false; the rest as `sim.launch.py` | passed to `sentry_sim`'s `sim.launch.py` |
| `rviz_config` | autoaim | an RViz file, or the name of one in `rviz/` (`combined`) |
| `namespace` | | robot namespace (multi-robot groundwork): the robot's topics and the aim nodes under `/<namespace>` (`aim_solution`, `gimbal/attitude`, `/aim/*`, `/odin1/*`, `/robot/odometry`, `/cmd_vel`, ...); `/clock`, `/tf`, `/aim_target/*` and `/sim/armor_truth` stay shared. Gazebo topics and TF frames are not prefixed yet, so a world still holds one robot. multi-robot operator control is not supported |

Solver and tracker gains can also be changed while it runs:
`ros2 param set /aim_solver_node actuator_delay_s 0.1` (parameters marked `[live]` in
`aim_params.yaml`).

## One controller for a running simulation

Use Practice controls in the dashboard or `./arc control`. The terminal's current
help is authoritative for target trajectories and keyboard bindings. Browser WASD
controls the Sentry only; do not assume terminal target keys work in the browser.
Manual input is disabled in the Nav2 autonomy scenario. For ownership, release and
stop behavior see [DASHBOARD.md](../../docs/DASHBOARD.md).

### Where a mode starts: the base pose

**Choosing a mode starts it from the canonical base pose.** `M` and `1`-`5` stop the target, put it back
at the position and heading it spawned with, drop everything from the mode before (position, the yaw a
spin accumulated, the trajectory phase, any manual velocity) and start the chosen mode at phase 0.
Pressing the mode that is already running does the same, so a mode key always re-arms the demo.

The base pose is not a constant anywhere: it is `Trajectory.state(0.0)` for the parameters the launch
gave the driver, which is exactly what `autoaim_sim.launch.py` writes into the spawned model's joints
(`target_model.target_sdf`, `initial_position`), or, for robot 2, where it places the model so its joints
start at 0 (`robot_model.robot_sdf`). One source, used by both.

Going home is a commanded jump that the joint position controllers follow at their velocity limits
(`target_model.CMD_MAX`), so the trajectory phase starts only after the target has had time to arrive
(`settle_time`, the distance divided by those limits plus a small margin). A strafe therefore does not
begin sweeping while the target is still travelling home. The yaw goal is always the equivalent of the
base yaw nearest the current one, so a spin that wound up 47 radians turns back by at most half a
revolution instead of unwinding every turn.

Entering a mode also takes that kind's motion parameters and **zeroes the ones it does not use**
(`params.scaled_params_for`), so a spin rate cannot survive into `static` and keep the target turning. A
value still at zero takes the kind's default from `params.TRAJECTORY_DEFAULTS`, so `3` really does strafe
on a run launched as `static`.

**Pause is the exception and resets nothing.** `P` freezes the target exactly where it is and stops the
trajectory phase; `P` again resumes the same sweep from the same place. Taking the target over with its
keys resets nothing either: manual driving starts where the target is.

**Why nothing fights over the target.** `aim_target_driver.py` is the only publisher of the target's
joint commands in every mode, and `TargetMotion` accepts a manual command only in manual mode and only
while not paused. The controller adds a second guarantee: it publishes a target command only in manual
mode, and sends zeros before leaving it.

### Stop and reset

| Action | Does | Does not |
|---|---|---|
| `SPACE` | zero both robots' velocity and the spin | move anything, reset any pose |
| `M`, `1`-`5` | stop the target, return it to base, start the chosen mode at phase 0 | touch the Sentry, respawn a model, reset the world or simulation time |
| `R` | the same, keeping the current mode | touch the Sentry or anything in Gazebo |
| `P` | hold the target's pose and freeze its trajectory phase | reset anything: resuming continues the same sweep |

There is deliberately **no Sentry reset and no world reset** in the controller. The Sentry is
physics-driven, so teleporting it mid-run would leave its wheels turning and can upset the contact
solver; `SPACE` stops it instead. Gazebo's own world reset (`Ctrl+R` in its window) also resets
**simulation time**, which desyncs the aim stack and the scorer — do not use it during a run; stop the
run instead.

`R` is the `reset_target` service, so it works from a script too:

```bash
ros2 service call /aim_target_driver/reset_target std_srvs/srv/Trigger
```

`drive` and `drive-target` still work exactly as before, and `trajectory` / `paused` can also be set by
hand:

```bash
ros2 param set /aim_target_driver trajectory strafe
ros2 param set /aim_target_driver paused true
```

**Not in the controller:** `gimbal_mode` and the auto-aim stack stay launch-time arguments.
`gimbal_mode` decides whether the spawned robot model has the gimbal yaw joint at all, and it is also
cached by the Type C emulator, the ground-truth detector and the scorer; switching it at run time would
desync four nodes and the model. The controller shows the mode and does not pretend to change it.

## Robot 2 (target:=robot)

A light, sensor-free opponent that replaces the single plate in the combined sim (`autoaim_sim.launch.py
target:=robot`; `robot_model.py`):

- **Four plates**, front-face centres **0.26 m** from the spin axis and leaning back **15 deg**, all at the
  plate height, laid out by `geometry.TargetGeometry`: the geometry CV_Detection's robot estimator assumes
  (`robot_estimator.armor_radius_m` 0.26, `armor_count` 4), so the tracker's spinning-robot model fits and
  `aim_params.yaml` needs no change. All four carry armor number 3. Each plate publishes its own pose, and
  the ground-truth detector, the armor truth and the metrics see all four (`plate_topics`): two plates of
  a spinning robot 2 are often in one detector message, and a solution hits when it hits any plate.
- **Solid**: a 0.56 x 0.56 x 0.22 m collision box (4 cm above the floor, friction 0.3), on the same
  world-anchored x / y / yaw joints as the plate, driven by velocity commands with effort limits (100 N,
  30 N*m). Walls stop it; a standing Sentry blocks it (about 190 N of tyre grip); a driving Sentry pushes
  it. `aim_target_driver.py` follows the commanded pose with feedback from its joint states, keeps a
  manual reference within 0.15 m of where it really is (no lurch after a wall), and stops it when the
  joint states stop.
- **Fixed height**: it cannot climb ramps or decks; they stop it like walls. The box is square, so how far
  it gets into a corner depends on its heading.
- Visible to the Sentry's Odin1 (it is a solid, rendered body) and to the cameras.

`ros2 run sentry_autoaim_sim check_robot_target.py` checks a running robot 2: plate rates, the plate
layout against `TargetGeometry` (to the micrometre), Odin1 points on it, armors per detector message,
aim solutions and the spin rate.

## Modes

`gimbal_mode:=fixed` (default) evaluates CV_Detection's tracker and predictor from a **fixed camera**: the
gimbal does not move (no yaw joint, no joint commands), the camera is `camera_pose`, and the Type C
firmware port is bypassed because there is no loop for it to close. The emulator publishes a constant
`gimbal/attitude` and the commanded aim relative to `camera_pose` on `/aim/commanded`
(Vector3Stamped, degrees: x yaw, y pitch). The launch overrides the solver's `compensate_gravity:=false`
(launch only, not in CV_Detection), so the scored ray is a straight line of sight; rows record
`gravity_comp`.

`gimbal_mode:=tracking` is the earlier behaviour: `aim_gimbal` yaw joint, Type C emulation, gravity
compensation (the scorer removes the solver's drop, 0.5 g t^2, before ray-casting).

What assumes the gimbal moves, and what happens in fixed mode:

| Code | Assumption | Fixed mode |
|---|---|---|
| `typec.py` filter, slew limiter, pitch clamp; `FirstOrderPlant` | a gimbal following the command | bypassed |
| `typec_gimbal_emulator.py` joint commands, chassis-yaw compensation, attitude from TF | moving joints | not sent; attitude constant from `camera_pose` |
| solver `actuator_delay_s` (prediction horizon) | time for the gimbal to arrive | not applicable; robot value 0 |
| solver `yaw/pitch_max_slew_deg_s`, `_accel_deg_s2` -> `minimum_slew_s`, `reachable` | slew time to the command | diagnostic only (gates `suggest_fire`); not scored |
| tracker / solver attitude interpolation at capture time | attitude changing between frames | fixed attitude: exact |
| metrics barrel arrow and `barrel_error_deg_mean` | a barrel that points | tracking only |
| `aim_gimbal` model, gimbal TF edges | yaw joint present | not enabled |

## Gazebo camera (optional)

`detection_source:=rendered` (or the older `camera_mode:=gazebo`; fixed mode only) adds a Gazebo camera
at `camera_pose` with the `camera_intrinsics` block, bridged to the real camera's topics `/image_raw`
and `/camera_info` (frame `camera_optical_frame`), with static TF
`odom -> aim_camera_link -> camera_optical_frame`.

**One calibration.** `config/camera.yaml` is the only place the lens is written down. The image size,
the `horizontal_fov` and the explicit `<lens><intrinsics>` of the generated SDF all come from that one
block, so the `K` matrix in `/camera_info` cannot drift from the rendered resolution.
`test/test_camera_calibration.py` checks that on the generated SDF (no Gazebo), and
`scripts/check_camera_info.py` checks the live topics against the same file:

```bash
ros2 run sentry_autoaim_sim check_camera_info.py       # while a rendered run is up
```

The calibration source is recorded in the header of `config/camera.yaml`: CV_Detection's solver FOVs
(79.2 deg x 63.78 deg) as a 640 x 480 image with square pixels. It is not yet the Basler's measured
calibration. The Sentry's own operator-view camera in `sentry_sim` is a **different** camera (68.8 deg)
and is not the solver's; see that package's README. Nothing
subscribes; the detector is not wired in. The near clip plane is 0.35 m because the Sentry model's camera
mount (`pitch_to_camera`, 0.05 m ahead of the pitch axis) is surrounded by CAD gimbal parts: the optical
axis is clear, but 47% of the image hits gimbal parts within 0.166 m. `scripts/save_camera_frame.py` saves a frame and finds both light bars.

## What you see

RViz (fixed frame `odom`): **yellow** camera -> true plate centre now; **cyan** the commanded aim; in
tracking mode **white** the barrel. `/aim/error` (Vector3Stamped, degrees: x yaw, y pitch, z total) and
`/aim/hit` (Bool) are published per scored solution; `/aim/plate_visible` per detector tick.

## Armor ground truth

Gazebo knows exactly where every armor panel is, so the simulation publishes it instead of making every
tool reconstruct it:

```bash
ros2 topic echo /sim/armor_truth --once        # ROS_DOMAIN_ID=42
```

`armor_truth_publisher.py` turns the plate pose Gazebo publishes (`/aim_target/plate_pose`, 200 Hz, from
the `OdometryPublisher` in the per-colour plate copy) into **`vision_msgs/msg/Detection3DArray`**, one
`Detection3D` per panel:

| Field | Meaning |
|---|---|
| `header.stamp` | simulation time of the pose (never a wall clock) |
| `header.frame_id` | the simulation world frame, published as `odom` |
| `detections[i].id` | `<robot>/armor_<index>`, stable and unique, e.g. `aim_target/armor_0` |
| `detections[i].results[0].hypothesis` | `class_id` `<team>:<armor_number>`, `score` 1.0 (it is ground truth) |
| `detections[i].bbox.center` | the panel pose: CV_Detection's plate frame (x right, y down, +z into the robot, origin at the front face centre) |
| `detections[i].bbox.size` | plate body width, height and thickness, read from `armor_plate/model.sdf` |

It is an array of identified panels, so more panels or more robots add entries and never fields or
topics. The single-plate target carries **one** panel, so the array has one entry. Robot 2
(`target:=robot`) carries **four**, each publishing its own pose (`/aim_target/plate_<i>/pose`), so the
array has four entries, `opponent/armor_0` to `opponent/armor_3`, all with the same stamp: a message goes
out once every plate has reported that simulation time. Nothing invents panels the simulator does not
have.

Chassis, turret, camera and LiDAR poses are already exact: Gazebo publishes TF for every link and
`/robot/odometry` is ground truth, so the truth channel only adds what TF does not carry.

`vision_msgs` is a run-time dependency (`sudo apt install ros-$ROS_DISTRO-vision-msgs`; the Docker
image has it). Without it the launch logs a warning and leaves the truth nodes out, and everything else
runs exactly as before.

## Aim error against ground truth

`aim_truth_eval.py` compares the **production** aim solution with the published truth and answers in
units you can act on. It complements `aim_metrics.py`, which still writes the per-run CSV and the
summary row:

| Metric | Meaning |
|---|---|
| angular error | angle between the line the solver aimed along and the direction to the true panel centre at t* (solution stamp + `prediction_horizon_s`), the same convention the scorer uses |
| miss distance | where that line crosses the panel plane, measured from the panel centre, in metres. "0.4 deg" becomes "2.1 cm at 3 m", against a 140 x 125 mm plate |
| range error | `solution.range` minus the true distance: how well the solver knows how far the target is |
| panel selection | `solution.selected_slot` (the plate slot CV_Detection's robot-state estimator chose) next to the truth panel the aim line points at, and the panel facing the camera most squarely |

Gravity compensation is removed before the comparison, so the error is the aiming error and not the
intended ballistic lift. Live numbers are on `/aim/truth_error` (`geometry_msgs/Vector3Stamped`: x
angular error deg, y miss distance m, z range error m), with a running line in the log every 5 s and one
`TRUTH EVAL SUMMARY` line at the end.

> With one simulated panel and a four-slot estimator model, `selected_slot` and the truth panel index
> are not the same index space. Both are reported, neither is judged; the check becomes meaningful when
> the target gains panels.

## Scores

Every solution the serial bridge would accept is scored at the time the predictor aimed for,
t* = capture stamp + `prediction_horizon_s`, against Gazebo's true plate pose at t*:

- **hit**: the ray from the camera along the commanded aim meets the true plate plane inside the plate
  body (140 x 125 mm, from the model).
- **aim_error_deg**: angle between the commanded aim and the direction to the true plate centre.
- **time_to_lock_s**: from run start until the error stays under `lock_threshold_deg` (1 deg) for 0.3 s.
- **plate_visible_frac**: share of detector ticks where the plate passed the detection gate.

Each run writes `run_<time>_<label>.csv` (one row per solution) and appends a row to `summary.csv`:

| Column | Meaning |
|---|---|
| `schema_version` | 2 |
| `run`, `gimbal_mode`, `team`, `trajectory`, `target_speed_scale`, `world`, `camera_pose` | the run |
| `gravity_comp` | 1 if the solver compensated gravity (tracking), 0 if not (fixed) |
| `duration_s`, `solutions` | run time scored and number of scored solutions |
| `time_to_lock_s`, `aim_error_deg_mean`, `aim_error_deg_rms`, `aim_error_deg_p95`, `hit_pct`, `plate_visible_frac` | as defined above |
| `firmware_variant`, `barrel_error_deg_mean` | tracking mode only |

**Schema 1** (before fixed mode): a `summary.csv` without `schema_version` is moved, unchanged, to
`summary_v1.csv` by the first schema-2 run. Its columns: `run, trajectory, duration_s, time_to_lock_s,
steady_rms_deg, steady_p95_deg, overshoot_deg, hit_rate_after_lock, hit_rate, rms_after_settle_deg,
hit_rate_after_settle, command_rms_deg, solution_rate, distance, speed, amplitude, frequency, spin_rate,
bullet_speed`, scored against a ballistic truth aim from the barrel (tracking only).

## Firmware

The Jetson only sends absolute yaw/pitch targets; the Type C board filters each packet, moves a
reference toward it every 5 ms and clamps pitch, and its PID follows. `typec_gimbal_emulator.py`
ports that path (`sentry_autoaim_sim/typec.py`) with two variants, values and sources in
`config/typec_sentry.yaml`:

- `accel_limited` (default): the firmware snapshot in CV_Detection's
  `yolo_cpp/test/fixtures/typec_vision_reference.hpp` (Type C revision ac220f66): 60 deg/s,
  360/240 deg/s^2, slew gain 8/s, target filter 0.2. `test/test_typec_fixture.py` compiles that header
  and checks the Python port against it (largest difference 0.0002 deg over +-77 deg of motion).
- `rate_limited`: controls_typec main (557596a): rate limit only, 700/360 deg/s, filter 0.55.

Pitch is clamped to +25 / -28 deg of IMU pitch (`robot_sentry.h:24-25`); the Sentry's yaw is unlimited.

## Limits of the model

- Motor loops are a first-order lag (`plant_tau_s`); real cascaded PID dynamics, saturation and
  backlash are not calibrated; fitting requires recorded physical feedback.
- The gimbal joints follow the emulator kinematically; chassis tilt is not compensated in pitch.
- Detections are perfect plate poses unless noise, latency or dropout are set; no camera image,
  exposure, motion blur or YOLO/PnP errors.
- The `aim_gimbal` model has the yaw joint between `turret_link` and `pitch_link`; the turret CAD
  visual stays on the chassis. The default sentry_sim model is unchanged.
