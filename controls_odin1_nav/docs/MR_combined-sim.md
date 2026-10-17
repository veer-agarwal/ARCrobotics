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
