# sentry_autoaim_sim

Auto-aim simulation for the Sentry. It runs CV_Detection's **real** tracker, processor and aim
solver (unchanged C++ nodes, the same parameters as the robot) against a moving armor-plate target
in Gazebo, with ideal detections and the Type C gimbal control emulated, and scores every run.

The target is a chassis box carrying one `armor_plate` (sentry_sim/models/armor_plate, CV_Detection's
plate frame: x right, y down, +z into the robot) starting at the capture point of the ARC 2026 field.
`scripts/check_plate_frame.py` checks the plate in the camera frame against CV_Detection's PnP corners.

The ground-truth detector reads the plate pose from Gazebo and publishes a detection only when the
plate passes the gate: within `max_range_m`, facing the camera within `max_view_angle_deg`, all four
light-bar keypoints inside the image, and no arena collision box on the line of sight. Otherwise it
publishes nothing, like a real detector that lost the target. Lens and gate are one block,
`config/camera.yaml` (640 x 480, fx = fy = 386.8: the solver's 79.2 deg FOV; not yet the Basler's real
calibration). `scripts/check_gt_detections.py` compares published corners with cv2.projectPoints.
The run uses its own Gazebo partition (`autoaim_<ROS_DOMAIN_ID>`); export it for `gz` CLI tools.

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

Needs ROS 2 Humble, Gazebo Harmonic and ros_gz installed natively, and CV_Detection (branch
`gazebo-sim-CV`) checked out next to this repository (or `CV_DETECTION_DIR`).

```bash
./scripts/run-autoaim.sh build
./scripts/run-autoaim.sh run                                    # static target, Gazebo + RViz
./scripts/run-autoaim.sh run trajectory:=strafe amplitude:=0.8 frequency:=0.5
./scripts/run-autoaim.sh run trajectory:=spin spin_rate:=6.0
./scripts/run-autoaim.sh run headless:=true duration_s:=20      # one scored run, then exit
./scripts/run-autoaim.sh sweep aim_solver_node.actuator_delay_s 0 0.1 0.2 -- trajectory:=constant
```

Everything runs on ROS domain 42, separate from the robot's vision stack (domain 37).

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `trajectory` | static | `static`, `constant` (triangle wave at `speed`, `+-amplitude`), `strafe` (sinusoid, `amplitude`, `frequency` Hz), `circle` (radius `amplitude`, `frequency` rev/s), `spin` (spinning top) |
| `team` | red | `red` or `blue`: the Sentry's side; the target's light bars take the enemy colour |
| `camera_standoff` | -2.0 | world x of the Sentry camera on the red side (mirrored for blue). From the Red Starting Zone (`-5.2`) the field walls hide the capture point |
| `plate_height` | 0.192 | world z of the target plate centre (0.18 m above the 0.012 m floor top; the Sentry's armor band is 0.11-0.25 m) |
| `camera_pose` | from `team` and `camera_standoff` | `'x y z yaw'` of the camera in the world (zero pitch and roll); shared by the detector, the metrics and the Gazebo camera |
| `target_offset_x`, `target_offset_y` | 0, 0 | world offset of the target's whole trajectory |
| `speed`, `amplitude`, `frequency`, `spin_rate` | 1.0, 1.0, 0.5, 0 (6 for spin) | trajectory shape; `spin_rate` (rad/s) adds rotation to any trajectory |
| `aim_params` | `yolo_cpp/config/aim_params.yaml` | the CV_Detection parameters under test |
| `aim_set` | | overrides, `"aim_solver_node.actuator_delay_s=0.1 armor_tracker_node.velocity_filter_tau_s=0.05"` |
| `firmware_variant` | accel_limited | `accel_limited` or `rate_limited`, see Firmware |
| `plant_tau_s` | 0.035 | motor-loop time constant (uncalibrated) |
| `detector_rate`, `latency_s`, `position_noise_m`, `angle_noise_deg`, `dropout` | 100 Hz, 0, 0, 0, 0 | detection degradation; 0 = ideal |
| `bullet_speed` | 18.0 | scoring; keep equal to the solver's `default_bullet_speed_mps` |
| `duration_s`, `log_dir`, `run_label` | 0 (until Ctrl+C), `~/sentry_autoaim_runs`, | run length and output |
| `world`, `headless`, `rviz` | arc_arena, false, true | scene |

Solver and tracker gains can also be changed while it runs:
`ros2 param set /aim_solver_node actuator_delay_s 0.1` (parameters marked `[live]` in
`aim_params.yaml`).

## What you see

RViz (fixed frame `odom`), from the gimbal pivot:

- **yellow**: to the centre of the scored plate, where it is now
- **cyan**: the solver's command (`aim_solution`), where the aimer wants to point
- **green**: the truth aim, where it should point to hit (exact motion, flight time, gravity, no latency)
- **white**: the barrel, where the gimbal points

On the robot the yellow arrow is drawn in image space by the detector preview; here both arrows are
drawn in 3D from the same quantities. Plot `/aim/error` (barrel vs truth) and `/aim/command_error`
(command vs truth) in rqt_plot or PlotJuggler: `x` yaw, `y` pitch, `z` total angle, degrees.

## Scores

Each run writes `run_<time>_<label>.csv` (50 rows per second) and appends one row to `summary.csv`:

| Column | Meaning |
|---|---|
| `time_to_lock_s` | first time the barrel stays within `lock_threshold_deg` (1 deg) of truth for 0.3 s |
| `steady_rms_deg`, `steady_p95_deg`, `overshoot_deg`, `hit_rate_after_lock` | after lock |
| `rms_after_settle_deg`, `hit_rate_after_settle` | after the first 2 s, also when a fast target is never held within 1 deg |
| `hit_rate` | share of ticks where a projectile fired along the barrel would pass through a plate (bullet speed, gravity, target motion during flight) |
| `command_rms_deg` | solver command vs truth: predictor quality without gimbal dynamics |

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

## First results (current robot gains, accel_limited, 35 ms plant: not calibrated)

| Trajectory | Result |
|---|---|
| static, 3 m, 15 deg off-axis | lock in 0.56 s, 0.06 deg RMS, every shot after lock hits |
| constant 1 m/s, +-1 m | ~5 deg RMS, 2-4 % hits |
| strafe 0.8 m at 0.5 Hz | 4 % hits |
| circle 0.8 m at 0.15 rev/s | lock 1.0 s, 2.2 deg RMS, 23 % hits |
| spin 6 rad/s | 27 % hits |
| constant, `actuator_delay_s` 0 / 0.1 / 0.2 | 2 / 2 / 57 % hits after settling |

On moving targets the solver's lead has the right sign and about 90 % of the right size; the error
is the gimbal trailing its command by about 4-5 deg. With these firmware values that lag is expected:
the slew rate is error x 8/s (2.4 deg behind a target crossing at 19 deg/s), plus the 0.2 packet filter
and the plant. `actuator_delay_s` is 0 on the robot, so the solver does not lead for it. Whether this
is the real "a little slow" depends on the firmware actually flashed and on the plant calibration.

## Limits of the model

- Motor loops are a first-order lag (`plant_tau_s`); real cascaded PID dynamics, saturation and
  backlash are not modelled until Phase 3 fits them to a real log.
- The gimbal joints follow the emulator kinematically; chassis tilt is not compensated in pitch.
- Detections are perfect plate poses unless noise, latency or dropout are set; no camera image,
  exposure, motion blur or YOLO/PnP errors.
- The `aim_gimbal` model has the yaw joint between `turret_link` and `pitch_link`; the turret CAD
  visual stays on the chassis. The default sentry_sim model is unchanged.
