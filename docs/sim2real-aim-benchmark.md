# Sim-to-real aim benchmark

> **Status: planned, not built.** This page records what a read of the code
> found and the plan agreed on 2026-12-07. None of the scenarios, configs,
> scripts or plots described below exist yet. The navigation sim-to-real demo
> comes first; this benchmark is the follow-up.

Goal: run the same armor plate tracking test in ArcSim and on the real Sentry,
compare the results, and record short clips of both. On the real side a
standalone rig (battery, Power Management Module, Main Control Module, an
armor plate holder and one lit armor plate) is moved by hand on a cart or a
turntable. This page covers the simulator side.

Read for this plan, all at these commits:

| Repository | Commit | What was read |
|---|---|---|
| isaac-sim | `ec3214a` (demo-prep) | `sentry_autoaim_sim`, `arc_sim`, `contract/`, `scenarios/`, `bench/` |
| CV_Detection, pin in `arc.repos` | `c510a54` (gazebo-sim-CV) | tracker, processor, solver, serial bridge, `basler.launch.py`, `services/stm-stack.env.example` |
| CV_Detection, particle filter | `d651abb` (safal/gpu-accelerated-particle-filter) | the diff against the pin |
| controls_typec (read-only) | `557596a` (main) | `robot_sentry.h`, `robot_cmd.c` |

## Decisions

Recorded on 2026-12-07, for when the work resumes:

1. **Aim height** is expressed with the solver's gravity-lift keys
   (`compensate_gravity`, `gravity_mps2`, `default_bullet_speed_mps`). No
   CV_Detection change for a true aim-height offset.
2. **Tracker version** is a pair (CV_Detection commit, estimator). The
   particle filter branch built with the EKF ("branch + EKF") is the control.
3. **Clips** come from `/camera/image` (the dashboard's robot camera view) plus
   a simulator-only overhead camera.
4. **Actuator delay**: sweep `actuator_delay_s` x firmware variant. The default
   stays at 0.
5. **Run the 36-run smoke grid** before any full sweep.
6. **Plate size and mounting height**: Veer gets the 2027 manual or measures
   the real plate, and sends the mounting height. Until then the values below
   are placeholders.

## What the code says that changes the brief

1. **No parameter sets how high on the plate the gimbal aims.** The solver aims
   at the estimated plate centre (`yolo_cpp/src/aim_prediction.cpp`,
   `predict_aim`). The Type C firmware has no aim offset either. The only thing
   that raises the aim is gravity compensation: with `compensate_gravity` on, the
   solver lifts the aim by 0.5 g t^2, t = range / `default_bullet_speed_mps`.
   At 3 m and 18 m/s that is 0.136 m, about 2.6 deg. A true offset would need a
   CV_Detection change. See decision 1.
2. **The simulated detector does not look at light-bar colour.** The ideal
   detector (`gt_armor_detector.py`) uses the plate's true pose and the bar
   geometry from the model file (the bar ends become the message's corners and
   bounding box). It always reports `is_enemy = true`. Colour matters to the
   real detector (`CV_STM_TARGET_COLOR`, `CV_STM_USE_MODEL_COLOR_CLASSES`) and to
   how the clips look. The auto-aim launch already colours the bars opposite to
   the Sentry's team (blue `0 0.4 1` for a red Sentry,
   `target_model.BAR_COLORS`). The real bars' colour is not measured.
3. **The likely reason 0.2 s of actuator delay works in the simulator.** The
   simulator's default firmware model is `accel_limited`: the Type C snapshot
   (revision `ac220f66`) that CV_Detection's closed-loop test uses, not
   controls_typec main. Its lag, as first-order time constants for small
   errors:
   - target filter, alpha 0.20 per 10 ms packet: about 45 ms;
   - proportional slew, `VISION_SLEW_ERROR_GAIN_S` 8 /s: about 125 ms;
   - the simulated motor loop, `plant_tau_s` 0.035 (uncalibrated): 35 ms.

   That is about 0.2 s, which a 0.2 s predictor delay cancels. The
   `rate_limited` variant (controls_typec main `557596a`: alpha 0.55, 700 deg/s
   yaw slew, no proportional term) lags about 12 ms plus the motor loop. With
   that firmware a 0.2 s delay would overshoot. `config/typec_sentry.yaml` says
   which firmware the Sentry runs is not confirmed. Hence decision 4 and the
   question to the controls lead below.
4. **The pinned CV_Detection code is not necessarily what the robot runs.** The
   pin `c510a54` is an older main (`938826e`) plus three simulator commits
   (`aim_params.yaml`, runtime-tunable parameters, timing tests). main
   (`f6d41cd`) is 19 commits ahead of that base. The robot's launch path also
   does not read `aim_params.yaml`: it uses `basler.launch.py` arguments from
   the git-ignored `services/stm-stack.env`. Runtime tuning with
   `ros2 param set` exists only on the pin (commit `5a3acec`).
5. **The robot-only pointing metric includes the gravity lift and any lead.**
   The angle between the gimbal direction and the detected plate direction is
   not zero when the gimbal leads a moving plate or aims above it for gravity.
   The plan takes the lift out using `aim_solution.flight_time` and `range`
   (both on the robot too) and also reports the raw angle.
6. **Motion details that differ from a hand-moved rig.**
   - The existing `constant` trajectory (a triangle wave, `geometry.Trajectory`)
     reverses instantly; a hand-pushed cart slows down first.
   - Spinning needs the plate's distance from the turntable axis as a
     parameter. With 0 the plate turns about its own centre.
   - The processor's robot model assumes four plates 0.26 m from the axis
     (`robot_estimator.armor_count` 4, `armor_radius_m` 0.26). With one plate on
     a turntable it may predict plates that do not exist, in the simulator and
     on the robot alike.
   - The ideal detector sees a plate up to 75 deg from face-on
     (`config/camera.yaml`, `max_view_angle_deg`). The real detector probably
     loses it earlier, and its pose gets noisier as the angle grows.
7. **The 2027 manual is not in the repository or in Drive.** The existing
   `armor_plate` model is a mockup of the DJI small armor: body 140 x 125 x 10
   mm, two light bars 10 x 55 mm with centres 135 mm apart. The bar box equals
   CV_Detection's small-armor PnP model (0.135 x 0.055 m). See decision 6.
8. **The scenario schema has no detector rate.** `gt_armor_detector.py` has a
   `rate` parameter and the launch has `detector_rate`, but a scenario's
   `perception` block only takes `latency_s`, `position_noise_m`,
   `angle_noise_deg` and `dropout`.
9. **Newer CV_Detection sends gimbal velocity; the simulated Type C board drops
   it.** On main and the particle filter branch, `stm32_serial_bridge` puts the
   aim point's yaw and pitch rates in the SP packet. That turns on the
   firmware's velocity lead (`VISION_VEL_LEAD_TIME_S`, 0.020 s on main). The
   pin sends zero velocity. `typec_gimbal_emulator.py` and `typec_serial.py`
   read only the angles, so firmware lead is not simulated for those versions.
10. **This repository operates simulated robots only** (`AGENT_CONTEXT.md`). The
    real side of the benchmark reads a recorded bag offline. The steps for
    recording on the robot are for people to follow.

## Parameters and their real-robot names

The benchmark config will hold every value below, with the real name next to
each, so a set chosen in the simulator can be copied to the robot by hand. On
the robot, CV_Detection values are `basler.launch.py` arguments set in
`CV_STM_EXTRA_LAUNCH_ARGS` in `services/stm-stack.env`.

### CV_Detection

Simulator: `yolo_cpp/config/aim_params.yaml` at the pin, overridden per run with
the auto-aim launch's existing `aim_params:=FILE` and `aim_set:=NODE.KEY=VALUE`.
Nothing under `deps/` is edited.

| Group | Key in `aim_params.yaml` | Robot launch argument | Pin value |
|---|---|---|---|
| Tracker | `armor_tracker_node.position_filter_tau_s` | `position_filter_tau_s` | 0.035 |
| Tracker | `armor_tracker_node.velocity_filter_tau_s` | `velocity_filter_tau_s` | 0.10 |
| Tracker | `armor_tracker_node.track_min_hits` | `track_min_hits` | 2 |
| Tracker | `armor_tracker_node.track_max_coast_s` | `track_max_coast_s` | 0.12 |
| Tracker | `armor_tracker_node.track_drop_s` | `track_drop_s` | 0.35 |
| Tracker | `armor_tracker_node.target_switch_min_score_delta` | `target_switch_min_score_delta` | 0.08 |
| Tracker | `armor_tracker_node.target_lock_hysteresis_frames` | `target_lock_hysteresis_frames` | 6 |
| Tracker | `armor_tracker_node.association_max_3d_distance_m` | `association_max_3d_distance_m` | 0.35 |
| Tracker | `armor_tracker_node.camera_translation_m` | `camera_translation_m` | `[0, 0, 0]` (the simulator sets `[0, -0.06, 0.05]` with a tracking gimbal) |
| Tracker | `armor_tracker_node.camera_mount_yaw_pitch_roll` | `camera_mount_yaw_pitch_roll` | `[0, 0, 0]` |
| Processor | `armor_processor_node.robot_estimator.enable` | `robot_estimator_enable` | true |
| Processor | `armor_processor_node.robot_estimator.use_ekf` | `robot_estimator_use_ekf` | true |
| Processor | `armor_processor_node.robot_estimator.armor_radius_m` | `robot_armor_radius_m` | 0.26 |
| Processor | `armor_processor_node.robot_estimator.armor_count` | `robot_armor_count` | 4 |
| Processor | `armor_processor_node.robot_estimator.min_updates` | `robot_estimator_min_updates` | 5 |
| Processor | `armor_processor_node.robot_estimator.coast_frames` | `robot_estimator_coast_frames` | 8 |
| Processor | `armor_processor_node.robot_estimator.center_gate_m` | `robot_center_gate_m` | 0.45 |
| Processor | `armor_processor_node.robot_estimator.plate_cluster_gate_m` | `robot_plate_cluster_gate_m` | 0.18 |
| Lead | `aim_solver_node.actuator_delay_s` | `actuator_delay_s` | 0.0 |
| Lead | `aim_solver_node.solver_latency_s` | `solver_latency_s` | 0.0 |
| Lead and aim height | `aim_solver_node.default_bullet_speed_mps` | `default_bullet_speed_mps` | 18.0 |
| Aim height | `aim_solver_node.compensate_gravity` | `compensate_gravity` | true |
| Aim height | `aim_solver_node.gravity_mps2` | `gravity_mps2` | 9.80665 |
| Solver | `aim_solver_node.plate_switch_margin` | `plate_switch_margin` | 0.15 |
| Solver | `aim_solver_node.max_frame_age_s` | `max_frame_age_s` | 0.25 |
| Solver | `aim_solver_node.max_measurement_age_s` | `max_measurement_age_s` | 0.15 |
| Solver (diagnostic only) | `aim_solver_node.yaw_max_slew_deg_s`, `pitch_max_slew_deg_s` | same names | 60, 60 |
| Solver (diagnostic only) | `aim_solver_node.yaw_max_accel_deg_s2`, `pitch_max_accel_deg_s2` | same names | 360, 240 |

How far ahead it leads: the prediction horizon is frame age +
`solver_latency_s` + `actuator_delay_s` + range / `default_bullet_speed_mps`
(`aim_prediction.cpp`). How high it aims: decision 1.

### Type C firmware

Simulator: `sentry_autoaim_sim/config/typec_sentry.yaml` (`accel_limited`, the
default) and `typec_sentry_main.yaml` (`rate_limited`, the
`firmware_variant:=rate_limited` launch argument), keys
`typec_gimbal_emulator.firmware.*`. The plan adds one launch argument for a
per-run firmware file.

| Key | Firmware constant | `accel_limited` | `rate_limited` |
|---|---|---|---|
| `firmware.target_filter_alpha` | `VISION_TARGET_FILTER_ALPHA`, `robot_sentry.h:50` | 0.20 | 0.55 |
| `firmware.target_vel_filter_alpha` | `VISION_TARGET_VEL_FILTER_ALPHA`, `robot_sentry.h:51` | 0.20 | 0.55 |
| `firmware.vel_lead_time_s` | `VISION_VEL_LEAD_TIME_S`, `robot_sentry.h:52` | 0.0 | 0.020 |
| `firmware.use_accel_lead` | `VISION_USE_ACCEL_LEAD`, `robot_sentry.h:53` | false | false |
| `firmware.tracking_keep_s` | `VISION_TRACKING_KEEP_MS`, `robot_sentry.h:54` | 0.2 | 0.2 |
| `firmware.yaw_max_slew_deg_s` | `VISION_YAW_MAX_SLEW_DEG_S`, `robot_cmd.c:28` | 60 | 700 |
| `firmware.pitch_max_slew_deg_s` | `VISION_PITCH_MAX_SLEW_DEG_S`, `robot_cmd.c:31` | 60 | 360 |
| `firmware.pitch_max_deg`, `pitch_min_deg` | `PITCH_MAX_ANGLE`, `PITCH_MIN_ANGLE`, `robot_sentry.h:24-25` | 25, -28 | 25, -28 |
| `firmware.yaw_max_accel_deg_s2`, `pitch_max_accel_deg_s2` | `VISION_*_MAX_ACCEL_DEG_S2`, only in CV_Detection `yolo_cpp/test/fixtures/typec_vision_reference.hpp` (Type C `ac220f66`, not on main) | 360, 240 | unused |
| `firmware.slew_error_gain_s` | `VISION_SLEW_ERROR_GAIN_S`, same fixture only | 8.0 | unused |

`robot_sentry.h` and `robot_cmd.c` are under `application/robot_configs/` and
`application/cmd/` in controls_typec, read at `557596a`.

### Not firmware constants

| Key | Where | Real counterpart |
|---|---|---|
| `plant_tau_s` 0.035 | launch argument, `typec_sentry.yaml` | None. It stands in for the cascaded angle and speed PID on the GM6020s (`robot_sentry.h:180-204`) and is not fitted to a logged run. |
| `attitude_receive_delay_s` 0.032 | `typec_sentry.yaml`, `stm32_serial_bridge_node` | The same bridge parameter. 0.032 is a simulator calibration; the robot's value is unknown. |

## Robot topics

Names are relative in the code; `basler.launch.py` sets no namespace or
remaps, so on the robot they are global.

**Confirmed from code** (the pin; the same names on the particle filter
branch):

| Topic | Type | Source |
|---|---|---|
| `/detector/armors` | `cv_auto_aim_interfaces/msg/Armors` | `armor_detector_node.cpp:480`. One message per processed frame, empty when nothing is detected (`:864`); `header.stamp` is the capture time (`:812`). |
| `/tracker/target` | `cv_auto_aim_interfaces/msg/Target` | `armor_tracker_node.cpp:197` |
| `/tracker/tracked_armors` | `cv_auto_aim_interfaces/msg/TrackedArmors` | `armor_tracker_node.cpp:194` |
| `/processor/target` | `cv_auto_aim_interfaces/msg/Target` | `armor_processor_node.cpp:102` |
| `/aim_solution` | `cv_auto_aim_interfaces/msg/AimSolution` | `aim_solver_node.cpp:107` |
| `/gimbal/attitude` | `cv_auto_aim_interfaces/msg/GimbalAttitude` | `stm32_serial_bridge_node.cpp:624`. Stamped at receive time minus `attitude_receive_delay_s`. |

`contract/interfaces.yaml` agrees for `aim_solution`, `gimbal/attitude` and
`detector/armors`. `services/stm-stack.env.example` sets `ROS_DOMAIN_ID=37` and
`ROS_LOCALHOST_ONLY=1`, so a bag has to be recorded on the Jetson itself.

**Not confirmed:** the robot's own `services/stm-stack.env` (git-ignored), the
CV_Detection commit and the Type C firmware it runs, its
`attitude_receive_delay_s`, and whether its service wrapper adds a namespace.
These are the questions below. Every topic name in the scripts will be
configurable.

Draft record command, to confirm once those answers are in (container name
from `UV_CONTAINER_NAME` in the env example; untested):

```bash
docker exec -it cv-stm-stack bash -lc 'ros2 bag record -s sqlite3 -o ~/aim_rig_MOTION_SET /detector/armors /tracker/target /tracker/tracked_armors /processor/target /aim_solution /gimbal/attitude /rosout'
```

## Planned design

### Skeleton rig in the simulator

- A new target (`target:=rig`): one `armor_plate` on a thin post, no robot body.
- One scenario file holds every value of a test, so the same motion can be
  repeated on the real rig: distance from the Sentry, motion type, speed, path
  length, rpm, the plate's distance from the spin axis, plate height, plate
  colour (validated as the opposite of the Sentry's team), and the detector's
  rate, latency, position noise, angle noise and dropout.
- Motions: stationary; linear back and forth across the line of sight at a set
  speed over a set path length (today's `constant` trajectory); spinning in
  place at a set rpm.
- Placeholder values until decision 6: plate centre 0.192 m above the floor
  (the opponent model's plate height), 3.0 m from the Sentry camera, plate
  0.20 m from the turntable axis.
- The Sentry uses `gimbal_transport: serial`, so the production
  `stm32_serial_bridge` is in the loop as on the robot.

### Shared metrics (robot signals only)

The same code computes these from a simulator bag and a robot bag:

- **Pointing angle**, mean and max (deg): the angle between the gimbal
  direction and the detected plate direction, from `/detector/armors` and the
  tracker's camera extrinsics. Reported raw and with the solver's gravity lift
  taken out (finding 5).
- **Gimbal lag** behind its command: the delay that best aligns
  `/gimbal/attitude` with `/aim_solution`, and the RMS difference.
- **Time to first lock**: from the first detection until the pointing angle
  stays under 1 deg for 0.3 s (`aim_metrics.py`'s thresholds).
- **Tracker hold fraction**: the share of time `/tracker/target` reports
  `has_target` and state `TRACKING`.

Simulator-only columns, from ground truth:

- true pointing error, mean and max (deg): the gimbal against the true plate;
- the dashboard's "% of aim rays on the plate" (`aim_metrics.py`'s `hit`).

The robot-bag script will also measure the real detector's frame rate,
latency (receive time minus `header.stamp`), jitter and dropped frames, and
print the scenario `perception` values that would make the ideal detector
match.

### Sweep

One CSV row per run. Columns:

- the tracker version (commit, estimator) and every gain and aim value, taken
  from the nodes' live parameters;
- `actuator_delay_s` and the firmware variant;
- the motion and its speed or rpm;
- the detector settings;
- the seed and the repeat number;
- the metrics above.

Runs are headless and repeated 3 times, with seed = 1 + repeat. A run ID per
row makes the sweep resumable after a crash.

Runtime: about 1 minute per run on Veer's PC (RTX 2070 Super, WSL2). Recent
runs reached their last readiness gate about 19 s after start, then add the
3 s start delay, 20 s of tracking and teardown. The sweep will measure this on
its first runs and print the estimate before it starts.

Proposed grid (EKF at the pin, ideal detector):

- Motions (7):
  - stationary;
  - linear over a 2.0 m path at 0.5, 1.0 and 1.5 m/s;
  - spin at 20, 40 and 60 rpm, plate 0.20 m from the axis.
- Parameter sets (12):
  - the robot's current values;
  - `actuator_delay_s` 0.05, 0.10 and 0.20;
  - `velocity_filter_tau_s` 0.05 and 0.20;
  - `position_filter_tau_s` 0 and 0.07;
  - the robot values and the three delays again with `rate_limited` firmware.

| Grid | Runs | Time |
|---|---|---|
| Smoke (run first): stationary, linear 1.0 m/s, spin 40 rpm; robot values and the three delays, `accel_limited`; 3 repeats | 36 | about 40 min |
| Full: 7 motions x 12 sets x 3 repeats | 252 | about 4.5 h |
| Detector pass: delay sets on `accel_limited` with a "realistic" detector, later replaced by values measured from the robot bag; 7 x 4 x 3 | 84 | about 1.5 h |

### Clips and comparison

- MP4s of `/camera/image` and of a simulator-only overhead Gazebo camera, with
  a small burned-in label: sim or real, motion, speed or rpm, parameter set.
  The same labelling script works on real clips.
- One PNG per motion type, sim and real side by side for each parameter set,
  falling back to sim only while there is no robot data.

## Running a second CV_Detection checkout

Without changing `deps/` or `arc.repos`:

1. Clone the branch commit into `~/arc/cv_checkouts/<sha>` (detached, outside
   `deps/` and outside this repository).
2. Build it into its own workspace, `workspace/cv/<sha>`. `arc_sim` already
   honours `ARC_DEP_CV_DIR` (`paths.dep`) and `ARC_WORKSPACE_DIR`
   (`backends/gazebo.py`). The dashboard's Local Development mode uses the same
   idea for Controls. Whether `./arc bootstrap` and `./arc up` accept the
   override without complaint is still to be checked.
3. The sweep picks a checkout per run and writes its commit and the estimator
   that actually ran into the CSV.

The whole workspace, simulator packages included, must be built against that
checkout: the particle filter branch changes three message definitions, and
ROS 2 Humble does not detect mismatched message builds between nodes.

## The particle filter branch

`safal/gpu-accelerated-particle-filter` at `d651abb` (last commit 2026-12-07,
still moving) is main `f6d41cd` plus 22 commits. Against the pin it is 41
commits ahead and 3 behind; 144 files, +35,598 / -860 lines. It is not the pin
plus a particle filter.

What it changes:

- **Estimator.** An opt-in particle filter robot estimator
  (`robot_estimator.use_particle_filter`, `robot_estimator.particle_count`
  16384 by default, tuned at 65536, `pf_smooth_output`,
  `merge_duplicate_robots`, `confirmed_ring_gate_m`, `pf_*` and `ekf_q_*`
  tuning). On the robot it is chosen with `CV_STM_ROBOT_ESTIMATOR=ekf|pf` and
  `CV_STM_AIM_TUNING_ARGS` in `services/stm-stack.env`.
- **Solver.** Fire gates (`fire_*`) and a spin mode that holds on the
  plate-crossing point (`spin_center_aim_rad_s`, `plate_aim_below_spin_rad_s`).
- **Tracker and PnP.** A Hungarian-assignment hang fix, innovation and
  reprojection gates, and unreliable-normal plate association.
- **Parameters.** Every key in the table above still exists on the branch.
  Neither main nor the branch has the pin's runtime tuning: values are read at
  start-up.
- **Serial bridge.** Sends aim velocity to the Type C board (finding 9);
  link auto-restore.
- **Messages.** `AimSolution` gains `center_aim`, `fire_reason`, fire errors
  and tolerances, `has_angular_velocity`, `yaw_velocity` and `pitch_velocity`.
  `TrackedArmor` gains three fields and `TrackedArmors` six counts.
- **Config.** `yolo_cpp/config/aim_params.yaml` does not exist on this branch.
  The benchmark always passes its own parameters file, so this does not block
  it.

Because the branch also brings main's 19 commits and its own solver, tracker
and bridge changes, comparing the pin's EKF with the branch's particle filter
mixes all of that into the result. Hence decision 2: compare the branch with
the EKF against the branch with the particle filter.

**No GPU needed in the container.** The particle filter builds:

1. a CUDA backend when `nvcc` 12 or newer is present at build time (the ArcSim
   image has no CUDA toolkit);
2. otherwise an OpenMP CPU backend when CCCL headers (`YOLO_CPP_CCCL_ROOT`) and
   OpenMP are found;
3. otherwise a stub, and `use_particle_filter` silently falls back to the EKF
   with a warning in the log.

The plan uses the OpenMP backend: the header-only CCCL checkout goes in the
checkout's workspace and `docker/entry.sh` passes `YOLO_CPP_CCCL_ROOT` to the
build. Each run saves the processor's "Robot estimator: ..." log line, so a
silent fallback cannot be reported as a particle filter run. The CPU cost at
65536 particles and 100 Hz is unmeasured.

## Build order

When the work resumes, on branch `sim2real` (off demo-prep; it also holds the
navigation sim-to-real work):

1. Skeleton rig, the scenario fields, the gain config with real names, the
   sweep with the shared metrics, and this page turned into a user guide. Then
   check in with Veer.
2. Clip recording.
3. The robot-bag script, tested on a bag recorded from the simulator.
4. The comparison plots.

The smoke grid runs before any full sweep. Each step is committed, pushed to
GitLab and mirrored to `ARCrobotics/isaac-sim/`.

Planned files: `simulation/sentry_autoaim_sim/sentry_autoaim_sim/rig_model.py`,
the `target:=rig` and firmware-file launch arguments, a rig robot type and
`perception.rate_hz` in `scenarios/schema.json`, `arc_sim/scenario.py` and
`arc_sim/backends/gazebo.py`, `scenarios/rig_*.yaml`, `bench/aim/` (gain sets,
sweep, ROS-free metrics, bag extractor, plots, clips) and host tests in
`tests/unit/`.

## Questions for the controls lead

1. **Which CV_Detection commit and `services/stm-stack.env` does the Sentry
   run?** The env file is git-ignored, so its gains, target colour, domain and
   any `CV_STM_EXTRA_LAUNCH_ARGS` are not in the repository. Without them a
   gain set chosen in the simulator cannot be compared with what the robot
   used.
2. **Which Type C firmware is on the Sentry?** controls_typec main (`557596a`,
   rate limited: alpha 0.55, 700 deg/s yaw slew), the accel-limited snapshot
   `ac220f66` that CV_Detection's tests model (alpha 0.20, 60 deg/s,
   proportional slew), or something else? This decides the simulator's gimbal
   lag and so the actuator delay that looks best (finding 3).
3. **What is the robot's `attitude_receive_delay_s`** in `stm32_serial_bridge`?
   It shifts every `/gimbal/attitude` stamp, and with it the measured gimbal
   lag and pointing angle.
4. **Does the robot's service wrapper (`stm-stack.sh`, `stm-stack-entrypoint.sh`)
   add a ROS namespace?** `basler.launch.py` adds none, but the topic names in
   the record command depend on it.

## Waiting on Veer

- The 2027 ARC manual's armor plate size, or measurements of the real plate.
- The rig's plate mounting height.
