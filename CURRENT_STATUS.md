# Current status

Updated 2026-11-09. This is the verification summary for the current working tree.
Saved runs are local, ignored evidence; they are not distributed with a clone.

| Area | Implemented | Verification / limit |
|---|---|---|
| Production autonomy | Controls cloud filters/restamper, calibrated OctoMap, occupancy relay, planar robot frame, Nav2, smoother/collision monitor and serial MCU adapter | **Live baseline passed** on the development host, 2026-10-21: `20261021-202555-autonomy-verification-mswhb_yp`. About 12 cm goal error and 64 cm minimum robot-center-to-box-surface clearance. Zero added LiDAR range noise; not AGX qualification. |
| Localization | `odin_output_emulator.py` provides Odin-shaped odometry/TF to production consumers | Ideal Gazebo pose, **not physical Odin SLAM or relocalization**. Production frame conversion runs; the estimator does not. |
| Odin1 sensor model | Firmware 0.13.1 layout and rates: `/odin1/cloud_raw` 10 Hz in the driver's fields (x y z f32, intensity u8, confidence u16, offset_time f32) through `odin1_cloud_relay.py`; `/odin1/imu` 400 Hz with ICM-42605 datasheet white noise; vendor-default imu -> lidar extrinsic | Unit-tested on the host (packing, xacro defaults, contract). **Live rates, field layout and the autonomy/opponent checks with the relay in the loop are not yet verified in the container.** confidence 1000 and offset_time 0 on every point (gpu_lidar has no motion distortion); no Odin SLAM consumes the cloud in simulation. |
| Chassis | Actual production adapter → MCU protocol PTY → virtual MCU → Gazebo motors, with echo/health | Live motion, stop, timeout and feedback verified. Firmware dynamics remain uncalibrated. Autonomy uses production-filtered safety clouds; non-autonomy MCU practice uses raw cloud. |
| Aim / gimbal | Actual CV tracker, processor, solver and serial bridge; virtual Type C with source-time detector correction | Serial path exercised. Complete moving-gimbal timing and settled-aim acceptance still require a passing consolidated hardware report; don't infer this from the autonomy pass. |
| Camera / CV | Gazebo RGB and paired CameraInfo, dashboard POV; ideal armor detections | Camera verified at 640×480 with paired timestamps. The real image detector is not connected. |
| Shooting | Optional attributed RMOSS ProjectileShooter, individual armor collisions, physical impact events, manual Fire | Harmonic compilation and isolated Gazebo flight/armor/body/wall/expiry checks were verified. Full production-aimed ROS/dashboard shooting acceptance remains pending. No ammo/heat authorization. |
| Dashboard | Tactical map, POV, scenarios, recording, resets, Browser WASD, terminal and gamepad selection | Browser WASD confirmed working by the operator. Gamepad hardware acceptance remains pending. Match state is a manual placeholder. |
| Click navigation | Practice-control toggle and numeric goals → existing production goal interface | JavaScript coordinate/bounds/error checks pass. Live map-click-to-motion verification remains pending. Marker means requested goal, not accepted or arrived. |
| Local Controls development | Read-only selected checkout, isolated workspace, affected-package rebuilds, source hashes and parameter demonstration | Host/package-selection and launcher checks pass. **Selected-checkout compilation and Gazebo verification pending** using the dashboard's “Verify local autonomy and stop”. |
| Decision-making | Match Autonomy uses an XML BehaviorTree.CPP executor for match guards, patrol, retreat, hold, spin and scanning. Rule boxes in `sentry_rules.xml` choose the action from HP, heat and the dashboard's manual ammo | Compiled and focused policy/ROS transport tests passed in the lab image. Operator reported successful Gazebo patrol, retreat at HP 100, resumption at HP 400 on the former 0–400 scale, and XML branch display on 2026-11-05. HP is now real HP, 0–400, with retreat below 252 (2026-11-11; it was 0–100, retreat below 63, from 2026-11-05); post-normalization live acceptance, match-end stopping and quantitative motion acceptance remain unverified. Rule boxes (2026-11-08) and live rule replacement through `rules_xml` (2026-11-09): parity with the earlier tree, rule, rejection and reload tests, and ROS ammo, hold and reload tests passed in a Humble container outside the lab image; lab-image build and Gazebo runs are pending. The dashboard's rule editor (2026-11-09) has validator, launcher and real `sentry_tree`/bridge tests; its live test in `./arc` is pending. Navigation validation retains the original production mission manager. See [XML strategy](docs/XML_STRATEGY.md). |
| AGX Orin | Native ARM64 image/build path, bounded builds, architecture guards and environment evidence | Operator reports physical AGX startup and autonomy acceptance passing on 2026-10-26. Interactive performance is poor; interval profiling and post-optimization acceptance are pending. |

## Production, simulated and idealized

Stable mode uses the full SHAs in `arc.repos`: Controls `673be11…`, CV `c510a54…`.
Local Development selects an existing Controls checkout while CV remains pinned.
The dashboard and `run.json` record the selected source; source changes are never
committed or pushed by ArcSim.

Production owns tracking/aiming, serial adapters, cloud processing, mapping,
Nav2 and planar frame conversion. ArcSim owns virtual boards, motor/sensor models,
worlds, opponents and UI. Detections and Odin localization output are idealized.

`/aim/hit` scores an analytical aim ray; physical projectile contact events are
separate. Neither decrements HP or authorizes firing. Match Pause pauses the
placeholder timer, not Gazebo physics.

## Remaining acceptance

- `./arc check --hardware`: complete ROS drive/aim/camera/physical-shot checks.
- Dashboard **Local Development → Verify local autonomy and stop**: prove the
  chosen source/mapping binary and 0.1 m/s production parameter in Gazebo.
- Map-click navigation, gamepad hardware, reset/record workflows: interactive checks.
- `./arc check --autonomy` on AGX: native build, GPU sensors and actual navigation.

Host tests and historical package test passes are useful regression evidence,
but aren't blanket acceptance of later changes. Keep each run's `verification.json`,
`run.json` and logs when reporting a pass.

## Not implemented

Physical Odin estimator/relocalization; real camera-based detector integration;
measured sensor/motor fidelity; multiple independently controlled Sentries;
referee damage, ammunition, heat, death/respawn and match rules; autonomous
opponent strategy and complete competition match strategy.

The Controls fallback remains untouched. See [architecture](docs/ARCHITECTURE.md)
for execution paths and [roadmap](ROADMAP.md) for the next milestones.
