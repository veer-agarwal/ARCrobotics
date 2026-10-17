# Auto-aim sim: fixed camera, ARC 2026 arena, armor plate, slower target

Branch `odin1-gazebo-sim`. The work was staged on local branches `sim-bootstrap` and `autoaim-sim`,
rebased onto Kaylie's Part 2 (`2f7de5c`) and fast-forwarded into `odin1-gazebo-sim`; commit hashes
below are the rebased ones. See "Rebase onto Part 2" at the end.
CV_Detection is unchanged in this round (`gazebo-sim-CV` stays at `5a3acec`).

## Purpose

The simulation evaluates CV_Detection's real tracker and predictor against a moving armor plate seen
from a **fixed camera**, with metrics that mean something. It does not evaluate gimbal control: in the
default `gimbal_mode:=fixed` the gimbal never moves. `gimbal_mode:=tracking` keeps the earlier Type C
gimbal emulation.

## Baseline (before step 0)

| Check | Result |
|---|---|
| controls_odin1_nav `autoaim-sim` HEAD at the start | `28b0fcb` (now `b7769df`), clean |
| CV_Detection `gazebo-sim-CV` HEAD | `5a3acec`, clean |
| controls_typec `main` HEAD (read-only) | `557596a` |
| CV_Detection tests | 63/63 |
| Smoke test | 16/16 plain sim; 24/24 with the aim stack (16 + `use_sim_time` on 8 aim nodes). Now 26/26: see [Smoke count since 469bc84](#smoke-count-since-469bc84) |

## Steps

### 0. kill_stale stops only this sim's processes (`75da4d3`)

`sim.launch.py` used `pkill -f "gz sim"` and `pkill -f parameter_bridge`, which ended every matching
process on the machine, including shells whose command line contained the words. Every process the
launch starts, and their descendants, are now recorded as `pid starttime` in
`~/.local/state/sentry_sim/launch_domain<ROS_DOMAIN_ID>_<GZ_PARTITION>.pids`; `kill_stale` stops only
those PIDs whose `/proc` start time still matches.

- Acceptance: two unrelated headless Gazebo servers (partitions `unrelated1`, `unrelated2`) running;
  launch A hard-killed with SIGKILL, leaving its Gazebo server and five nodes orphaned; launch B started
  and stopped.
- Output: `kill_stale: stopped the processes recorded in .../launch_domain58_default.pids (1 needed
  SIGKILL)`; A's orphans gone; both unrelated servers still running.
- Deviation: my first acceptance attempt measured the wrong PIDs (`setsid` wrappers); rerun with the
  real PIDs and per-partition process listing.

### 1. ARC 2026 field as the default `arc_arena` (`14ec7b1`)

`arc_arena_1.sdf` copied unchanged to `ros_ws/src/sentry_sim/worlds/arc_arena.sdf`; default for
`sim.launch.py` and `autoaim_sim.launch.py`; `test_arena` stays selectable. Start poses: red
(-5.25, 0, 0), blue (5.25, 0, pi). No bridge node, topic or frame changed.

- Acceptance: `gz sim -s -r --iterations 200 worlds/arc_arena.sdf` -> exit 0, no output;
  `gz sdf -k` valid; model checks 161/161; smoke 24/24 (aim stack) in `arc_arena` and in
  `world:=test_arena`; plain sim smoke 16/16 in `arc_arena`, spawned at (-5.25, 0, 0).
- Deviations: the new world declares `physics type="ignored"` (Gazebo then uses DART); `check_model.py`
  now accepts `dart` or `ignored`. `make_arena.py` generated the old arena; it now writes
  `arc_arena_legacy.sdf` so it cannot overwrite the new file. `demo_drive.py` still describes the old
  arena layout (not changed).

### 2. armor_plate model and chassis-box target (`3d696f6`)

`models/armor_plate` copied into sentry_sim with two changes: light bars 56 -> 55 mm (CV_Detection is
the source of truth), and the **source header was wrong**: roll +90 deg (and its example pose
`1.5708 0 3.1416`) puts +y up and faces the plate toward -Y; the mount is roll -90 deg,
rpy `(-pi/2, 0, yaw_into - pi/2)`. Comment and example corrected; geometry otherwise untouched.
The target is a 0.40 x 0.40 x 0.15 m chassis box carrying one plate (fixed joint), plate centre at
z 0.192 (0.18 m above the 0.012 m floor top; the Sentry's armor band is 0.11-0.25 m), facing the Sentry,
starting at the capture point. `team` sets the enemy light-bar colour; `camera_standoff` places the camera.

- Acceptance: `ros2 run sentry_autoaim_sim check_plate_frame.py` (target static, headless).
- Output: the four light-bar keypoints in the Sentry camera frame match the CV fixture convention
  (x right, y down, z into the robot, corners at z = 0) to **0.0000 mm**, plate axes to 3e-7.
- Deviations / fixes found on the way:
  - `ros_gz_sim create` (`-string`, and `-file`, which sends the contents) left the joint to the nested
    plate unresolved; the plate fell and its collision crashed DART/ODE (`aabbBound` assertion; reproduced
    standalone). The target is spawned by `sdf_filename` through Gazebo's create service, after the Sentry,
    and the runtime plate copy has no collision (the target is visual only).
  - Humble scopes the environment of included launch files; the extra model directory reaches the
    server through a new `sim.launch.py` argument `gz_resource_path`.
  - A stale Gazebo server on the default partition was answering spawn requests (gz transport ignores
    `ROS_DOMAIN_ID`). The auto-aim run now uses its own partition `autoaim_<ROS_DOMAIN_ID>`.
  - The checker's expectation was made independent of camera pitch (the first version assumed a level
    camera while the tracking-mode gimbal was pitched down).

### 3. Ground truth from the plate model with a detection gate (`02430d7`)

The detector reads the plate pose Gazebo publishes for the armor_plate model and the keypoints from the
model file. Gate: within 8 m, facing the camera within 75 deg, all four keypoints inside the image, and
no arena collision box on the line of sight (occlusion, option (c)). Otherwise nothing is published.
The occlusion boxes are the 20 box collisions of the world file only (`geometry.world_collision_boxes`
reads `worlds/arc_arena.sdf`: one static model, `arc_field`, floor and tiles skipped). The Sentry is
spawned from its URDF at run time and the target from its own SDF, so neither robot's geometry (nor the
target chassis) can occlude the plate. Checked: no box name refers to the robot; the four `*_base_*` boxes
are the field's bases.
`config/camera.yaml` is the one `camera_intrinsics` block.

- Acceptance: `ros2 run sentry_autoaim_sim check_gt_detections.py` (and `--expect-none`).
- Output:
  - target at (0, 0): published corners equal `cv2.projectPoints` of the model keypoints from the
    Gazebo plate pose to 0.00001 px over 20 frames; `pose_camera` to 0.0000 mm; plate 28.7 px wide;
  - `target_offset_y:=2.5`: 0 detections in 8 s, gate "outside the field of view";
  - `camera_standoff:=-5.2` (Red Starting Zone): 0 detections, gate "occluded by long_base_m_c".

### 4. Fixed camera and summary schema 2 (`b569d3c`)

`gimbal_mode:=fixed|tracking` (default fixed). Fixed: `aim_gimbal` not enabled, no joint commands, firmware
port bypassed, constant attitude from `camera_pose`, commanded aim on `/aim/commanded`, solver
`compensate_gravity:=false` set in the launch (CV_Detection unchanged). Metrics score every accepted
solution at t* = capture stamp + `prediction_horizon_s` against Gazebo's true plate pose at t*.
`summary.csv` is schema 2; the schema-1 file is moved unchanged to `summary_v1.csv` (verified
byte-identical, also for the real `~/sentry_autoaim_runs`).

- Acceptance: one headless static run per mode.
- Output: fixed: `plate_visible_frac` 1.000, `aim_error_deg` mean 0.000, hit 100 %, `gravity_comp` 0.
  Tracking: aim error 0.011 deg, hit 99.9 %, `gravity_comp` 1.
- Fix found on the way: the Gazebo server is a grandchild of the launch and outlived every timed or
  interrupted run. `sim.launch.py` now interrupts its own grandchildren on shutdown (step 5 adds escalation).
- Smoke in fixed mode uses the default (Phase 1) TF edge list, since the model is the default model: 24/24.

### 5. target_speed_scale and trajectory bounds (`dc95382`)

`target_speed_scale` (default 0.5) multiplies speed, spin rate and frequency. Trajectories start at the
capture point; amplitudes are sized from the FOV (below). The launch logs each run's envelope.

- Acceptance: `ros2 run sentry_autoaim_sim measure_target_speed.py` with `trajectory:=constant`.
- Output: median plate speed from Gazebo 1.0000 m/s at scale 1.0, 0.5000 m/s at scale 0.5:
  **ratio 0.500**.
- Fix found on the way: headless Gazebo can hang on SIGINT; a detached watchdog now sends SIGTERM at 4 s
  and SIGKILL at 8 s to this launch's own grandchildren if they are still the same processes. Five
  consecutive timed and interrupted runs left no server behind.

### 6. Optional Gazebo camera (`49d8ce4`)

`camera_mode:=gazebo` (fixed mode): a Gazebo camera at `camera_pose` with the intrinsics block, on
`/image_raw` and `/camera_info` (frame `camera_optical_frame`), static TF
`odom -> aim_camera_link -> camera_optical_frame`. Nothing subscribes.

- Acceptance: `ros2 run sentry_autoaim_sim save_camera_frame.py`, frame viewed.
- Output: plate, sticker and both blue light bars visible; bars at x = 305 / 334 px (the ground truth
  projects them at 305.6 / 334.4); plate 30.1 px wide; K = [386.8 0 320; 0 386.8 240; 0 0 1].
- Deviation: the Sentry model's camera mount (0.05 m ahead of and 0.06 m above the pitch axis) is
  surrounded by the CAD gimbal; the first frame showed mostly the shooter's own parts. The camera's near
  clip plane is 0.35 m; `camera_pose` and the ground truth are unchanged. (Measured after the run: the
  mount is not enclosed and the optical axis is clear; 47% of the image hits gimbal parts within 0.166 m.
  See the questions for Wafleem.) Moving the mount forward would put
  the Sentry base into the short wall at x = -2.41 for the default standoff.

## Final verification

Clean rebuild of sentry_sim, sentry_autoaim_sim, cv_auto_aim_interfaces and yolo_cpp: CV_Detection
63/63, sentry_sim 11/11, sentry_autoaim_sim 25/25. Smoke: plain sim 16/16, aim stack 24/24.
(The local clang-format lint for yolo_cpp needs `ament_cmake_clang_format`, which is not installed here;
a no-op stub was used for the build, so that one lint test was not run.)

### Results (summary.csv schema 2; fixed, red, target_speed_scale 0.5, arc_arena, 30 s each)

| Trajectory | time_to_lock_s | aim_error_deg mean | hit % | plate_visible_frac |
|---|---|---|---|---|
| static | 0.02 | 0.000 | 100.0 | 1.000 |
| constant (+-1.3 m, 0.5 m/s) | 0.11 | 0.172 | 97.1 | 1.000 |
| strafe (+-1.3 m, 0.25 Hz) | 0.21 | 1.124 | 74.0 | 1.000 |
| circle (r 0.8 m, 0.125 rev/s) | 0.13 | 0.222 | 100.0 | 1.000 |
| spin (3 rad/s, one plate) | 1.87 | 2.774 | 72.4 | 0.387 |

All runs: `gravity_comp` 0, about 2990 scored solutions (spin 1147: the plate is visible 39 % of the
time, as expected for one plate and a 75 deg view gate). Strafe's error is the predictor lagging the
sinusoid's acceleration; spin's is plate re-acquisition each turn. Not gimbal performance: the gimbal
does not move.

### FOV numbers

Camera block: 640 x 480, fx = fy = 386.8, cx 320, cy 240 (the solver's 79.2 deg HFOV as square pixels):
HFOV 79.20 deg, VFOV 63.64 deg (the solver's 63.78 deg is not exactly consistent with 79.2 deg on a
4:3 square-pixel image).

| Range | Width | Height |
|---|---|---|
| 5.25 m (Red zone to capture point) | 8.69 m | 6.51 m |
| 2.0 m (default `camera_standoff` -2.0) | 3.31 m | 2.48 m |

Trajectory bounds at the default standoff: lateral +-1.3 m (plate 0.25 m inside the image at 2 m);
circle radius 0.8 m through the start point (x 0..1.6 m); wall clearance >= 0.72 m (constant, strafe),
0.53 m (circle), 2.02 m (static, spin); plate inside the image for every sample.
From the Red Starting Zone (`camera_standoff:=-5.2`) the capture point is hidden by `long_panel_m`,
`long_base_m` and `short_base_m`; line of sight first clears around x = -2.0.

### Plate dimension comparison (mm)

| | CV_Detection PnP (`small_armor_*`) | Source mockup | Committed model |
|---|---|---|---|
| Light-bar centre spacing | 135.0 | 135.0 | 135.0 |
| Light-bar length | 55.0 | 56.0 | **55.0** |
| Keypoints | (+-67.5, +-27.5, 0) | (+-67.5, +-28.0, 0) | (+-67.5, +-27.5, 0) |
| Plate body (hit test) | not modelled | 140 x 125 | 140 x 125 |

### What assumes the gimbal moves

| Code | Assumption | Fixed mode |
|---|---|---|
| `typec.py` filter, slew limiter, pitch clamp; `FirstOrderPlant` | a gimbal following the command | bypassed |
| `typec_gimbal_emulator.py` joint commands, chassis-yaw compensation, attitude from TF | moving joints | not sent; attitude constant from `camera_pose` |
| solver `actuator_delay_s` (prediction horizon) | time for the gimbal to arrive | not applicable; robot value 0 |
| solver slew/accel limits -> `minimum_slew_s`, `reachable` | slew time to the command | diagnostic only (gates `suggest_fire`); not scored |
| tracker / solver attitude interpolation at capture time | attitude changing between frames | constant: exact |
| metrics barrel arrow, `barrel_error_deg_mean` | a barrel that points | tracking only |
| `aim_gimbal` model and gimbal TF edges | yaw joint present | not enabled |

### Input files (sha256)

| File | sha256 |
|---|---|
| `arc_arena_1.sdf` | `2f0d0588eac74af2011c54486195e1ba1af09cf194502fe3844697b320d60db7` |
| `armor_plate/model.config` | `1eb8b764094983854a53126568394e30bf11b21b11f81d72f359c098960b637e` |
| `armor_plate/model.sdf` | `433e05ef0503f22aec47b065ec5899ef7b01af781b6cf0ee9249a125744c62ca` |
| `armor_plate_ref.png` | `d5b9d9107c1dc1b263a75ac353f18a73df7f69db19651de2c9acac1ce49147dc` |

### Files changed

controls_odin1_nav (`b7769df..49d8ce4`, plus this document):

- sentry_sim: `worlds/arc_arena.sdf`, `worlds/make_arena.py`, `models/armor_plate/{model.config,model.sdf}`,
  `launch/sim.launch.py`, `CMakeLists.txt`, `test/check_model.py`
- sentry_autoaim_sim: `launch/autoaim_sim.launch.py`, `config/{camera.yaml,camera_bridge.yaml,autoaim_bridge.yaml}`,
  `sentry_autoaim_sim/{camera.py,geometry.py,params.py,target_model.py}`,
  `scripts/{aim_metrics.py,gt_armor_detector.py,typec_gimbal_emulator.py,check_plate_frame.py,check_gt_detections.py,measure_target_speed.py,save_camera_frame.py}`,
  `test/test_geometry.py`, `CMakeLists.txt`, `README.md`
- `scripts/run-autoaim.sh`, `docs/MR_autoaim-sim.md`

CV_Detection: none.

## Known notes

- At shutdown `aim_target_driver.py` can print `Exception ignored in Future.__del__ ... 'Task' object
  has no attribute '_exception'`: an rclpy Humble garbage-collection message; the process exits cleanly.
- Use `GZ_PARTITION=autoaim_<ROS_DOMAIN_ID>` with `gz` CLI tools during an auto-aim run.

## Questions for Wafleem

- The solver FOVs (79.2 x 63.78 deg) imply a 4:3 image, but the Basler a2A1920-160ucBAS is 1920 x 1200
  (16:10), and `basler.launch.py` has no `camera_fx/fy/cx/cy` (defaults 0). We need the real calibration
  (and the lens) to replace `config/camera.yaml`.
- Where is the camera on the gimbal? The Sentry model's mount (`pitch_to_camera`: 0.05 m ahead of and
  0.06 m above the pitch axis) is placed in the CAD gimbal's parts.
  - Measured distance inside the `pitch_link` mesh along the line of sight: **0 m**. A ray along the
    optical axis (pitch_link +x, pitch 0) from the mount crosses none of the 26 `pitch_link` CAD meshes
    (nor the 177 `turret_link` ones), and rays along +-x, +-y, +-z each cross an even number of surfaces
    (0, 0, 0, 2, 0, 14), so the mount is not inside a closed part. The optical axis is clear.
  - What the camera does see of the gimbal: 386 of 825 rays sampled across the 640 x 480, fx 386.8 image
    (47%) hit gimbal parts, the farthest at 0.166 m (`pitch_link` cad_152..156, the parts below and to the
    side of the mount); 0.131 m for cad_35, 0.120 m for the turret's cad_17. The 0.35 m near clip clears all of it.
  - Method: Moller-Trumbore ray casts against the STL triangles placed by `urdf/sentry_visuals.xacro`
    (`cad_visuals_pitch` with the pitch axis at turret z 0.482, and `cad_visuals_turret`), camera at
    turret (0.05, 0, 0.542). An earlier note said the mount is "inside the CAD gimbal, which reaches 0.26 m
    ahead"; that was wrong: the pitch meshes reach 0.199 m ahead of the pitch axis, the turret meshes
    0.289 m, and neither is on the line of sight.

## Rebase onto Part 2

Kaylie's `2f7de5c` (Part 2 ROS interfaces) bridges the Gazebo cloud and odometry to `/odin1/cloud_raw`
and `/robot/odometry` through `launch/gazebo_bridge.launch.py` and `config/gazebo_bridge.yaml`
(`bridge.yaml` is kept but no longer loaded). The Gazebo-side topics, controls and TF are unchanged.
Her bridge, topics and frames are kept as she wrote them; the world default (`arc_arena`) and start
poses are ours.

- Conflicts: only in prose (`README.md`, `docs/simulation/ODIN1_SIM.md`, `sentry_sim/docs/DETAILS.md`);
  her text kept, plus the link to `BOOTSTRAP.md`. No code conflicted.
- Follow-up `4607efb`: `smoke_check.py` and `BOOTSTRAP.md` use `/odin1/cloud_raw` and `/robot/odometry`.
  The auto-aim launch waits for the Gazebo topic `/odom`, which did not change.
- Re-verified after the rebase (clean build): CV_Detection 63/63, sentry_sim 11/11 (+16/16
  `test_part2_interfaces.py`), sentry_autoaim_sim 25/25; smoke 16/16 in `arc_arena` and `test_arena`,
  24/24 with the aim stack; fixed static run unchanged (lock 0.02 s, error 0.000 deg, hit 100%).
  Rates before -> after: cloud 15.2 -> 15.2 Hz, odometry 50.0 -> 50.0 Hz (simulation time), `/clock`
  984 -> 992 Hz wall, real-time factor 0.98 -> 0.98.

## Smoke count since 469bc84

Kaylie's `469bc84` adds two aim-stack nodes, `armor_truth_publisher` and `aim_truth_eval`. The smoke
test checks `use_sim_time` on every node, so the aim-stack count is now **26/26** (16 + 10 aim nodes).
The plain sim stays 16/16 headless (17/17 with the GUI, which adds RViz).

Verified 2026-10-08 on `469bc84` plus the Gazebo startup fix: smoke 26/26 native (aim stack),
16/16 in the `run-sim.sh` container.
