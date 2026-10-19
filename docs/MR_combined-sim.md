# Combined sim: the Odin1 nav sim and the auto-aim sim on one Sentry

Branch `combined-sim`, from `odin1-gazebo-sim` at `673be11`.

## Purpose

One launch with one Gazebo world (`arc_arena`), one Sentry and one Gazebo partition, in which the
Odin1 cloud and IMU, `/robot/odometry`, `/clock` and the auto-aim pipeline run together. Before this,
the nav sim (`run-sim.sh sim`) and the auto-aim sim (`run-autoaim.sh run`) were separate entry points
with different images, containers and defaults. `autoaim_sim.launch.py` already included
`sim.launch.py`, so the combined launch reuses it rather than copying it.

The branch also adds a robot `namespace` launch argument (default empty, so every name stays as it
is), as groundwork for several robots.

## Commits

| Commit | What |
|---|---|
| `c014341` | `namespace` argument for `sim.launch.py` (`sentry_sim/namespacing.py`): ROS topics and nodes under `/<namespace>`, Gazebo model named after it; `/clock`, `/tf`, `/tf_static` shared |
| `41cbd67` | `autoaim_sim.launch.py` takes the nav sim's spawn (`start:=auto\|red\|blue\|custom`) and options (passed to `sim.launch.py`), plus `rviz_config`; every default reproduces the old launch |
| `e944f2c` | `namespace` for the auto-aim layer: the aim nodes, `aim_solution`, `gimbal/attitude`, `/aim/*` and the aim camera under it; the target and armor truth shared |
| `00166b7` | `smoke_check.py` expects the auto-aim gimbal's TF tree (`turret_link -> gimbal_yaw_link -> pitch_link`) when it is running |
| `5fbc274` | `combined_sim.launch.py` (tracking gimbal, operator camera, `rviz/combined.rviz`) |
| `25785d2` | `run-autoaim.sh run --combined`, `run-sim.sh combined` (Docker, container `ultraviolet-sentry-sim`) |
| this one | docs |

## Verification (WSL2, RTX 2070 Super, Docker Desktop 29.8.1)

| Check | Result |
|---|---|
| Unit tests | sentry_sim 50 + 15 new; sentry_autoaim_sim 110 + 9 new; all pass |
| `sim.launch.py` default, native headless | smoke 16/16, RTF 1.00 |
| `sim.launch.py namespace:=red_sentry` | smoke 16/16 on the `/red_sentry` topics; only `/clock`, `/tf`, `/tf_static` global; drives from `/red_sentry/cmd_vel` (1.2 m) |
| `autoaim_sim.launch.py` default (what `run-autoaim.sh run` starts) | smoke 26/26; same spawn (-2.05, 0, 0) and `camera_pose` string as before |
| `autoaim_sim.launch.py gimbal_mode:=tracking namespace:=red_sentry` | CV parameters loaded in the namespace (`hfov_degrees` 79.2), `/red_sentry/aim_solution` 100 Hz, gimbal on target |
| `combined_sim.launch.py`, native headless | smoke 27/27, RTF 1.00; `check_odin1_cloud` PASS; `check_part2_interfaces --mode stopped` PASS; `aim_solution` 100 Hz; standing 100% hits (median 0.01 deg); strafing 1.6 m and turning 16 deg 80% hits (median 1.5 deg); 100% once stopped |
| `run-sim.sh combined headless:=true`, then arc-sim (`aeeee74`) `./arc check --live` with `ARC_DEP_CONTROLS_ODIN1_NAV` on this branch | ALL CHECKS PASSED: contract tests 88/88, smoke 27/27 at RTF 0.99, Odin1 cloud PASS, interfaces (stopped) PASS |
| Same, aim in the container | `aim_solution` 99 Hz; 100% / 80% / 100% hits as natively |
| `./arc check --live` with nothing running (arc starts `run-sim.sh sim` from this branch) | ALL CHECKS PASSED, smoke 16/16 |
| `run-sim.sh combined` with the GUI | Gazebo GUI and RViz (`combined.rviz`) up; smoke 27/28: RTF 0.80, at the threshold (WSLg rendering) |
| `run-sim.sh combined --lite` | smoke 27/27, RTF 0.92 |
| `run-autoaim-docker.sh run --combined headless:=true duration_s:=20` | tracking, static target: 100% hits, summary row written |
| `run-autoaim.sh run --combined headless:=true`, native | smoke 27/27 |

## Notes for reviewers

- After pulling, rebuild: `./scripts/run-sim.sh build`, `./scripts/run-autoaim-docker.sh build` (or
  `./scripts/run-autoaim.sh build` natively). The workspaces are symlink installs, which pick up edited
  files but not new ones (`sentry_sim/namespacing.py`, `combined_sim.launch.py`, `combined.rviz`).
  arc's `bootstrap` builds only when `install_docker` is missing, so an existing arc checkout needs
  `./scripts/run-sim.sh build` run in it too.
- The combined default is `gimbal_mode:=tracking`, so the TF tree has the gimbal yaw joint. The nav
  edges (`odom -> base_footprint -> turret_link -> odin1_link -> {lidar, imu}`) are unchanged.
- `run-autoaim.sh run` and `run-autoaim-docker.sh run` without `--combined` behave as before.
- The namespace is ROS-side only. Before two robots can share a world, the Gazebo topics in the robot
  description and the TF frames need the prefix too. `run-autoaim.sh drive` and `control` and
  `run-sim.sh drive` publish the unnamespaced `/cmd_vel`.

## For Kaylie (her files; nothing changed there)

- `run-sim.sh combined` runs in the compose `autoaim` service because the `sim` image (`dev` stage) has
  no OpenCV or `vision_msgs` and the `sim` service does not mount CV_Detection. If the `sim` image became
  the `autoaim` stage, or the `sim` service mounted CV_Detection, `run-sim.sh sim` could start the
  combined launch directly, and arc could too.
- arc: a scenario with `stack.autoaim: true` could start `run-sim.sh combined` with the scenario's
  arguments. Gates could add `aim_solution`, `gimbal/attitude` and `/sim/armor_truth`. The contract's
  `smoke_tf_edges` and `joint_names` should list the auto-aim gimbal variant (`gimbal_yaw_link`,
  `yaw_joint`).
- `run-autoaim-docker.sh` fixes its container name (`ultraviolet-sentry-autoaim`), so arc's live checks,
  which look for `ultraviolet-sentry-sim`, cannot see a run started with it.
- The `autoaim` compose service gets the GPU only from the overlay a script adds; `run-sim.sh combined`
  adds it with `targets_detect_gpu_mode`, as `run-autoaim-docker.sh` does.

## Robot 2 and one controller window (2026-10-19)

The combined sim's single armor plate is replaced by **robot 2**, a solid, sensor-free opponent with four
plates that the auto-aim tracks, and one controller window drives both robots at once: `W`/`A`/`S`/`D`
the Sentry, `I`/`J`/`K`/`L` + `U`/`O` robot 2, the arrow keys spin it. Design: ADR 0034.
`run-autoaim.sh` keeps the single plate by default (`target:=robot` there too).

| Commit | What |
|---|---|
| `b55d9c0` | the controller reads arrow keys (`control.tokenize`, `autoaim_control.read_keys`) |
| `f4e65f6` | `robot_model.py`: four plates at 0.26 m / 15 deg, solid body, effort-limited velocity joints |
| `6f1180f` | world-frame keyboard input, lead limit, `take_over`, `VelocityTracker` |
| `e502b6a` | `aim_target_driver.py target:=robot`, `/aim_target/cmd_vel_world`, `~/take_over`, `robot_bridge.yaml` |
| `b621cb5` | ground-truth detector, armor truth and metrics for N plates (single plate unchanged) |
| `f2f421a` | `autoaim_sim.launch.py target:=plate\|robot`, `check_robot_target.py` |
| `d25e139` | the combined sim uses robot 2 |
| `c23be0c` | one controller window (dedicated keys, spin, take-over, `use_sim_time`) |
| `cc783cf` | `run-sim.sh control`; the combined launcher opens it |
| this one | docs, ADR 0034 |

| Check | Result |
|---|---|
| Unit tests | sentry_sim 65; sentry_autoaim_sim 172 (119 before: TAB tests rewritten, keys, robot model, robot motion added) |
| Plate mode (`run-autoaim.sh` default) | smoke 26/26; `check_plate_frame`, `check_gt_detections` PASS; old and new `aim_metrics.py` scoring the same 20 s strafe side by side give identical summaries (1989 solutions, 1.1313 deg, 74.2584%) |
| Driver, robot mode, against fake joints (no Gazebo) | follows a strafe, holds after take-over, stops at a simulated wall with the push bounded to 0.75 m/s, no lurch on release, spins at 4.02 rad/s for 4 |
| Robot 2 standing (native, tracking) | smoke 27/27; plates 200 Hz; layout 0.000 mm vs `TargetGeometry`; 533 Odin1 points on robot 2; aim 100% |
| Robot 2 spinning at 4 rad/s | yaw rate +4.00; 95 of 181 detector messages carry two plates; aim 100%; processor `TRACK_STATE mode=robot` |
| Wall | driven into the centre block, it stops where its square box touches the face at its heading (y -2.011) |
| Sentry contact | a standing Sentry blocks it at x -1.463 (the Sentry moved 0.1 cm); a driving Sentry pushes it 2.0 m |
| Controller, native, on a pty | `W` and `I` held together: the Sentry 1.9 m and robot 2 1.9 m along +X; `Left` spins it; `use_sim_time` true |
| Docker: `run-sim.sh combined headless:=true` + `run-sim.sh control` | robot check PASS; both robots driven at once; smoke 27/27 (RTF 0.92) |
| arc-sim `./arc check --live` (`ARC_DEP_CONTROLS_ODIN1_NAV` on this branch) | ALL CHECKS PASSED: contract tests 88/88, smoke 27/27, Odin1 cloud, interfaces; with the controller open 28/28 |
| Desktop `run-combined-sim.bat` (GUI) | Gazebo, RViz (`combined.rviz`) and the controller window come up; robot check PASS; everything closes when the sim stops |

Notes:

- After pulling: `./scripts/run-sim.sh build` and `./scripts/run-autoaim-docker.sh build` again (new files:
  `robot_model.py`, `robot_bridge.yaml`, `check_robot_target.py`).
- `run-autoaim.sh control` and `run-autoaim-docker.sh control` get the new keys too; `drive` and
  `drive-target` are unchanged.
- In the combined sim a hit is a hit on any plate, so its scores are not comparable with single-plate runs.
