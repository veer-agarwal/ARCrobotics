# Hardware interface parity (P2)

ArcSim exists to test the real robot stack before the hardware is available.
This page records, interface by interface:

- what the production code sees in simulation;
- what it would see on the Sentry;
- what still differs;
- what each gap needs to close.

The matrix itself lives in one file, `contract/parity.yaml`.
`./arc parity` reports it, and the dashboard's **Interface parity** panel (developer mode) shows it.

The rule behind every row: **production code must not know whether the
hardware below it is real or simulated.** ArcSim replaces hardware, never
production nodes. Ideal detections and Odin-output emulation are explicit truth-derived
hardware substitutes; truth-isolation checks prohibit direct validation-topic subscriptions.

## Verdicts

| Verdict | Meaning |
|---|---|
| `MATCHED` | Same interface, and the production side is the real code |
| `PASS` | `MATCHED`, and a live check confirmed it on this run |
| `PARTIAL` | Same interface; rates, layout or dynamics are approximate (listed under *differences*) |
| `WRONG` | An interface exists, but it differs in a way production code would notice |
| `MISSING` | Not provided |
| `SIM_ONLY` | Exists only in simulation; there is no real counterpart |
| `FAIL` | A live check failed on this run |

A live check can only confirm or fail a row. It never upgrades one.

- A `PARTIAL` row whose checks pass stays `PARTIAL`, and the report says "live checks pass".
- A `MISSING` row stays `MISSING`.

## Complete hardware verification

`./arc check --hardware` performs one authenticated foreground session: restart
an existing ArcSim-owned run, incremental workspace build, simulator package
tests, hardware smoke startup, production process and PTY diagnostics, moving
gimbal timing, settled gimbal/camera/chassis acceptance, and shutdown in
`finally`. It builds the image only if missing and does not fetch or change
dependency checkouts. It refuses to stop an unrecorded container.

Each phase writes a log under `runs/*-hardware-verification-*/`, alongside
`verification.json` with exit codes and the path to the simulation run.
Failures remain failures; later independent checks still run to collect
results in the same privileged session. The moving check requires at least
5° measured excursion and 30 timestamped TF comparisons within 1°. It
records instantaneous tracking error separately from settled acceptance.
No Docker group, socket permissions or sudo configuration is changed.

## `./arc parity`

```
./arc parity --static           # the matrix alone, no simulator needed
./arc parity                    # + live checks against the running scenario (listen only)
./arc parity --drive            # + the chassis response check: MOVES THE ROBOT for about 45 s
```

The live checkers live in `simulation/arc_checks/`. They are ArcSim code and run in the container.

| Checker | Rows | What it checks |
|---|---|---|
| `check_sensor_parity.py` | LiDAR, IMU, robot odometry, camera info | Frames, fields, point budget, rate (against the simulator's and the robot's), monotonic stamps, unit quaternion, gravity; with the camera on, resolution, intrinsics and image/info pairing |
| `check_gimbal_parity.py` | Gimbal interface, autoaim command | `gimbal/attitude` frame, rate, `source_timestamped`, signs against TF (+yaw right, +pitch up, radians), pitch clamp; `aim_solution` frame, `output_mode absolute`, radians, stamps; tracking |
| `check_chassis_response.py` (`--drive`) | Chassis command, chassis state | Forward/backward, both strafes, both turns, combined, over-limit (mcu mode only), stop, command timeout. In mcu mode it also checks the production adapter's echo and `/mcu/bridge_healthy` |
| Truth isolation | (own row) | No production node subscribes to a `/sim`, `/aim_target` or `/aim` topic (`ros2 node info`) |

Reports are saved as `runs/<id>/parity.json` and `parity.md`, and the run's summary links them.
`./arc parity` exits 1 if any row is `FAIL`.

## Direct/MCU practice matrix (not the autonomy scenario)

`contract/parity.yaml` has the static practice-mode comparison. It does not model
the separate `jetson_autonomy` composition: production filters, mapping and Nav2
run there with ideal Odin output and production planar frame conversion. The
static MISSING/WRONG localization rows below must not be read as an autonomy run
result. See [Current status](../CURRENT_STATUS.md) and saved live reports.

| Interface | Group | direct | mcu | Main differences |
|---|---|---|---|---|
| Chassis command `/cmd_vel` | Controls | WRONG | **PARTIAL** | mcu: the adapter's safety cloud is `/odin1/cloud_raw` (no production cloud filter in sim); firmware dynamics unknown |
| Chassis echo / health | Controls | MISSING | **MATCHED** | none on the ROS side |
| Operator controller | Controls | PARTIAL | PARTIAL | The real DT7 remote bypasses ROS |
| Joint states | Controls | SIM_ONLY | SIM_ONLY | |
| Odin1 LiDAR | LiDAR | PARTIAL | PARTIAL | 10 Hz vs 4–10 Hz; driver field order and types, but confidence 1000 and offset_time 0 on every point; vendor-default extrinsic |
| IMU | IMU | PARTIAL | PARTIAL | 400 Hz both; ICM-42605 datasheet noise, not fitted |
| Odin1 odometry | Localization | MISSING | MISSING | SLAM runs on the device |
| Robot odometry | Localization | WRONG | WRONG | Truth, 3-D, odom = arena origin |
| map → odom | Localization | MISSING | MISSING | |
| TF tree | Localization | WRONG | WRONG | imu and turret_link have different parents |
| `/clock` | Localization | SIM_ONLY | SIM_ONLY | Nav2 hard-codes `use_sim_time: false` |
| Camera (detector input) | Camera | MISSING | MISSING | The detector cannot read a ROS image (CV-1) |
| Camera info | Camera | SIM_ONLY | SIM_ONLY | |
| Production detector | Detector | MISSING | MISSING | CV-1 + CV-2/CV-3 |
| Autoaim command `aim_solution` | Autoaim | **MATCHED** | **MATCHED** | |
| Gimbal interface `gimbal/attitude` | Gimbal | PARTIAL | PARTIAL | Plant not fitted; `robot_id`/flags not published |
| Referee | Referee | PARTIAL | PARTIAL | The real transport does not exist on the robot either |
| Mission manager | Referee | MISSING | MISSING | |
| Nav2 | Nav2 | MISSING | MISSING | CTRL-1 + production-shaped localization |

## Scenario modes

These are scenario fields (`docs/SCENARIOS.md`). The dashboard shows the active
modes under the scenario name, and a banner whenever faults are on.

| Field | Values | Runnable today |
|---|---|---|
| `robots[].gimbal_transport` | `ros` (default baseline), `serial` (production bridge over SP/ST PTY) | tracking gimbal; serial live exercised, timing acceptance incomplete |
| `robots[].chassis` | `direct` (default), `mcu` | both |
| `robots[].input` | `keyboard` (default), `scripted`, `gamepad`, `nav` | keyboard, scripted, nav; browser gamepad for manual practice |
| `robots[].stack.detector` | `ground_truth`, `real` | ground_truth |
| `robots[].stack.localization` | `truth` (default), `odin_emulated`, `production` | truth, odin_emulated; physical production estimator absent |
| `faults` | per channel, below | yes |

### `chassis: mcu`: the production adapter against a virtual MCU

```
/cmd_vel ─► mcu_velocity_adapter.py   (production, run unchanged from deps/controls_odin1_nav)
              │ A5 velocity + A3 authority frames, 20 Hz, CRC8/CRC16
              ▼
           /tmp/arc_mcu_radar (PTY) ─► virtual_mcu.py (ArcSim, simulation/arc_hardware)
              ▲ A6 echo frames            │ decodes with the production protocol module
              │                           ▼
   /mcu/cmd_vel_echo, /mcu/bridge_healthy  /arc/vmcu/cmd_vel ─► swerve_controller.py (motor layer) ─► Gazebo
```

What this covers:

- The adapter's limits (0.20 m/s, 0.35 rad/s).
- Its zero-after-0.25 s timeout and fail-closed behaviour.
- Wire signs, scaling and framing.
- The authority-release behaviour of ADR 0028.

The wire codec is checked byte for byte; the live response checker must
separately demonstrate motion, stopping, timeout and returned feedback.
The virtual MCU decodes frames with the production protocol module, imported read-only, not with a copy.

The one parameter override is `safety_cloud_topic:=/odin1/cloud_raw`. It is listed in the matrix.
The production cloud filters do not run in simulation yet.

### Gimbal serial boundary

The hardware smoke scenario selects `gimbal_transport: serial`. The unchanged
production `stm32_serial_bridge` opens `/tmp/arc_typec`. The existing gimbal
emulator owns the other PTY endpoint and the firmware/motor model. In this mode
it neither subscribes to `aim_solution` nor publishes `gimbal/attitude`: both
belong to the production bridge. Feedback comes from Gazebo TF, with angular
rates derived from successive measured transforms. The pinned executable uses
SP/ST, not the unused Seasky implementation. Only SP attitude is emulated;
referee ST status, firing and physical motor calibration remain absent.

`test_typec_serial.py` compiles packet functions from the production C++ source
and verifies commands, CRC recovery, feedback parsing and an actual PTY round
trip. This is protocol verification, separate from live Gazebo acceptance.
The ROS baseline remains available for comparison. The workstation capture
`/tmp/arc-live-topics.log` measured a common 32 ms feedback delay (2.012° raw
TF error, 0.760° residual); serial mode configures the production bridge's
existing `attitude_receive_delay_s` accordingly. This compensates simulator
TF/serial transport latency, not physical motor dynamics, and needs live
revalidation on other hosts. That receive offset exposed an existing detector
bug: old geometry had been stamped with the current time, beyond the unchanged
production 30 ms attitude matching limit. The ideal detector now uses a shared
panel source timestamp covered by camera TF; valid aim solutions must pass the
readiness gate. Live confirmation of that correction is pending.

The parity command holds the opponent stationary for three seconds before the
gimbal check and restores its original pause state on exit. The existing 1°
TF and 3° settled tracking thresholds remain unchanged. Dynamic spinning-target
performance is separate: the moving capture after chassis checks showed a
12.95° instantaneous tracking error. Passing settled acceptance does not
resolve that performance limitation.

### Faults

These are ArcSim-only. They are applied by `simulation/arc_hardware/fault_relay.py`, which starts before the sensor gates.
When a channel is on:

- the simulator publishes that topic under `/arc/raw/...`;
- the relay republishes it on the real name with the fault applied.

Production code is never changed.

| Channel | Source → consumer topic | Settings |
|---|---|---|
| `lidar` | `/arc/raw/odin1/cloud_raw` → `/odin1/cloud_raw` | `dropout`, `latency_s`, `noise_m` (x/y/z) |
| `imu` | `/arc/raw/odin1/imu` → `/odin1/imu` | `dropout`, `latency_s`, `freeze_after_s` |
| `odometry` | `/arc/raw/robot/odometry` → `/robot/odometry` | `dropout`, `latency_s`, `noise_m`, `noise_rad`, `freeze_after_s` |
| `camera` | `/arc/raw/camera/image` → `/camera/image` | `dropout`, `latency_s` |
| `aim_command` | `aim_solution` → the virtual Type C board | `dropout`, `latency_s` |
| `chassis_command` | `/cmd_vel` (or the virtual MCU output) → the motor layer | `dropout`, `latency_s` |

The relay logs a `FAULTS` summary (settings plus messages in, dropped, frozen) every 5 s to the run's log.
`run.json` and the run summary record the fault settings.

### Truth evaluation

The dashboard bridge compares truth with what the stack believes and writes `runs/<id>/eval.csv` at 10 Hz:

- target centre error;
- target plate error;
- gimbal yaw and pitch error against the line of sight.

The run summary reports the mean, p95 and max of each.
Truth flows only into evaluation. The truth-isolation check proves that no production node subscribes to it.

## Scenarios

| Scenario | Status | Purpose |
|---|---|---|
| `hardware_parity_smoke` | runs | chassis: mcu, camera on, opponent spinning at 3 rad/s; `./arc parity --drive` |
| `lidar_dropout` | runs | 30 % scans lost, 50 ms late |
| `camera_latency` | runs | camera 150 ms late; detections 100 ms late |
| `gimbal_delay` | runs | `aim_solution` 50 ms late to the gimbal |
| `lost_localization` | runs | odometry noise, then frozen after 30 s |
| `planned/real_detector_spin`, `planned/real_detector_strafe` | refused: CV-1, CV-2/CV-3 | the production detector on rendered frames |
| `planned/gamepad_practice` | refused: no mapping, no `joy` | a gamepad with the operator remote's mapping |

The planned scenarios live in `scenarios/planned/`, so the dashboard lists only scenarios that run.
`./arc check` validates them, and reports each one's blocker.
Moving one back into `scenarios/` is the signal that its blocker is gone, and the tests then require it to run.

## Production merge requests needed

None of these has been made. Each is a proposal for its repo's owners.

### CV-1: CV_Detection, a ROS image camera backend

- **Why:** the detector captures inside its process through `CameraBackend` (Basler, RealSense). Simulation can only offer a ROS `sensor_msgs/Image`.
- **Files:**
  - `yolo_cpp/include/yolo_cpp/camera_backend.hpp`
  - `yolo_cpp/src/camera_backend.cpp`: the factory at `camera_type`, about line 778
  - `yolo_cpp/package.xml` (`sensor_msgs`, `cv_bridge`)
  - a unit test
- **Change:** a `RosImageBackend` selected by `camera_type: ros_image`, with parameter `image_topic`. It converts the image to the same `FramePacket`, stamped with the image header time.
- **Why it is safe for production:** it is opt-in by parameter, and the default stays `basler`. No existing code path changes.
- **Note:** `armor_detector_node.cpp` restricts DeepStream to `basler`. The non-DeepStream path must accept `ros_image`.

### CV-2: CV_Detection, TensorRT 10 API

- **Why:** `detector_backend.cpp` uses the TensorRT 8 API (`setBindingDimensions`, `enqueueV2`), which TensorRT 10 removed. The x86 simulator image cannot get TensorRT 8 for its CUDA and Ubuntu.
- **Change:** port to `setInputShape`, `setTensorAddress` and `enqueueV3` behind a version check (`NV_TENSORRT_MAJOR`), keeping the TensorRT 8 path for the Jetson build.
- **Why it is safe for production:** the Jetson keeps compiling the same code. This needs a test on the AGX.

### CV-3: inference backend for the simulator (decision)

Pick one:

- **(a)** TensorRT 10 in the ArcSim image, plus CV-2. This is closest to the robot.
- **(b)** An ONNX Runtime backend in `detector_backend` behind a parameter. This is simpler on x86, but a different inference engine from the robot's.

ArcSim also needs to know which model file is the competition model (`legacy/` or `Training/`).

### Production launch portability

ArcSim currently loads production mapping/navigation nodes with simulation-time,
topic and deployment overlays in `sentry_sim/autonomy.py`. This already enables
Nav2; modifying production launch defaults is not a prerequisite for the passing
baseline. Upstream launch arguments and relative names remain useful for future
multi-robot composition and require the owning team's review.

## Localization and operator boundaries

The supported scenario value is `stack.localization: odin_emulated`. The emulator
publishes `/odin1/odometry`, `/odin1/odometry_highfreq` and `odom → imu`; production
`planar_robot_frame.py` owns body-frame conversion. Private model TF avoids duplicate
parents, and `map → odom` is ideal identity. This does not implement drift,
scan matching, saved-map relocalization or physical Odin firmware equivalence.
`stack.localization: production` remains unsupported.

### Odin1 sensor model (firmware 0.13.1)

`/odin1/cloud_raw` carries the Odin1 driver's point fields in the driver's
order: x, y, z FLOAT32, intensity UINT8, confidence UINT16, offset_time
FLOAT32. Gazebo's gpu_lidar cloud is bridged to the simulator-private
`/arc/sim/odin1/cloud_gz` and `odin1_cloud_relay.py` repacks it
(`sentry_sim/odin1_cloud.py`). The cloud runs at the Odin1's default 10 Hz and
`/odin1/imu` at 400 Hz. `imu → lidar` is the firmware's nominal extrinsic, not
the calibration of our unit.

Fidelity limits:

- gpu_lidar renders the whole frame at one instant. offset_time is 0 on every
  point, so there is no motion distortion to correct and a deskew by
  offset_time does nothing.
- confidence is 1000 on every point. The driver's
  `cloud_raw_confidence_threshold` (35) never drops a simulated point.
- intensity is Gazebo's laser_retro (0 unless the world sets it), rounded and
  clipped to 0..255. The real intensity scale is not documented here.
- The byte offsets (simulation: packed, point_step 19) and whether the real
  driver publishes an organized cloud are not recorded in these repositories.
  The simulation keeps the organized 240 × 180 cloud with non-finite no-returns,
  as before. Every consumer reads fields by name.
- **No SLAM consumes this cloud in simulation.** The Odin1's on-device SLAM is
  not simulated; Odin pose output comes from Gazebo truth
  (`odin_output_emulator.py`, the `odin_odometry` row is MISSING). The driver
  layout is for parity with the production cloud consumers
  (`filter_obstacle_cloud.py`, `filter_mapping_cloud.py`, the MCU adapter's
  safety cloud) and for a future SLAM-in-the-loop.

Browser gamepad practice already uses the existing command path with a deadman
and timeout. No ROS `joy` dependency is needed for that browser input. The planned
DT7-equivalent preset remains separate because physical remote mapping is absent.

## Live acceptance sequence

Use the consolidated operation on a GPU host:

```bash
./arc check --hardware
```

It builds, starts, captures checks and shuts down with logs. For autonomy use
`./arc check --autonomy`; the two operations establish different evidence.

**Pass criteria:**

- Chassis command `PARTIAL` (live checks pass) and chassis echo `PASS`.
- Autoaim command `PASS`; gimbal `PARTIAL` (live checks pass).
- LiDAR, IMU and camera info pass live.
- Truth isolation `PASS`.
- Exit code 0.
- `runs/<id>/parity.json` and `parity.md` exist.

Fault scenarios. Each should reach READY, show the fault banner on the dashboard, and log `FAULTS` lines:

```
./arc up scenarios/lidar_dropout.yaml --detach --headless && ./arc parity; ./arc down
./arc up scenarios/gimbal_delay.yaml --detach --headless && ./arc parity; ./arc down
```

- **lidar_dropout:** the reported LiDAR rate drops to about 70 % of 10 Hz. The rate is reported, not checked, so the LiDAR row still passes.
- **gimbal_delay:** the `tracking` check may FAIL. That is the expected, visible effect of the delay.

Dashboard: run `./arc`, switch to developer mode, start `hardware_parity_smoke`, then press **Run parity checks**. The table fills in. Click a row to see:

- the real and simulated interface;
- the latest result;
- the differences;
- the evidence.

The active modes appear under the scenario name.
