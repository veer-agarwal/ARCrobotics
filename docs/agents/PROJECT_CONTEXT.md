# Project Context for Agents

This file contains current project facts. Last review: 2026-08-17.

## Project purpose

The NYU ARC Controls Subteam maintains this project for Team Ultraviolet. The
project supports RoboMaster navigation. It is also a training project.

Teach by default. Implement only after a clear request.

## Hardware

- Verified reference: Jetson Orin Nano Developer Kit, 8 GB
- ARM64 architecture
- Ubuntu 24.04.4 host
- NVIDIA Jetson Linux R39.2
- Docker Engine, Compose, and NVIDIA Container Toolkit on the host
- ROS 2 Humble in an Ubuntu 22.04 container
- Manifold Tech Odin1 on USB 3.2

ROS 2 is not installed on the host. Host versions can change after an update.
Check them before you depend on an exact version.

Preflight recognizes other ARM64 NVIDIA Jetsons, including AGX Xavier,
Xavier NX, AGX Orin, and Orin NX. It warns that these platforms are unverified
and continues with the Docker, NVIDIA, USB, ROS, and display checks. A
preflight pass is not hardware acceptance for a new Jetson model.

## Localization design

The Odin1 supplies odometry, SLAM point clouds, mapping, and future saved-map
localization. The design does not use wheel encoder odometry.

The Odin1 will attach to the yaw-only turret. The turret is the navigation
body. The mecanum or X-drive chassis can rotate below it.

The current test robot is a 0.3048 m square. The Odin is elevated at its front
center and points forward. Its current case roll is intentional. The project
publishes level `base_footprint` pose and odometry for Nav2 while it keeps the
vendor `odom -> imu -> lidar` frames.

Manifold specifies a 0.20 m sensor minimum range. The project discards mapping
and obstacle returns inside that range. The physical mount must also keep the
first 0.20 m of the front field of view free of robot parts. These are separate
requirements.

The MCU transforms turret-frame velocity commands to the chassis frame. The
Jetson adapter keeps Nav2 output in the turret frame. See
[ADR 0001](../decisions/0001-turret-navigation-frame.md).

## Current milestone

Use the Jetson and Odin1 on the calibrated square test mount. Complete these
tests:

1. Publish ROS 2 sensor and pose topics.
2. Publish a correct TF tree.
3. Build and save a room map.
4. Start localization with the saved map.
5. Plan with a level robot frame and live floor rejection.

The Odin topic, TF, map-save, and saved-map localization flows have completed
hardware tests. The deterministic mapping pipeline passed stationary and slow
moving room tests. The moving map was saved, the moved Odin relocalized, and
planner-only Nav2 changed its route around a physical obstacle. A full-power-
cycle localization test and moving navigation acceptance remain. The standard
Nav2 navigation loop is scaffolded. The chassis adapter has a no-motor bench
path; robot movement remains unverified.

## Current repository state

- The GitLab integration branch is `main`.
- The MCU, referee, remote-access, and systemd work is based on
  `codex/mcu-jetson-bridge`.
- ADR 0023 accepts one operator-selected deployment profile for robot
  geometry, Odin mount calibration, saved-map identity, and named mission
  points. All map modes now take a deployment-profile path. There is no
  map-name-only compatibility interface.
- `run.sh` holds one shared host lock for mapping, localization, planning,
  navigation, and odometry. This prevents two project Odin drivers from
  opening the USB device at the same time.
- Mapping accepts only an unbound deployment profile. A successful save seals
  a map-local copy in `runtime/maps/<name>/deployment.yaml`. It hashes the Odin
  BIN, Nav2 YAML, referenced PGM, and source PCD. It also hashes the map-making
  configuration. It does not change the unbound source profile. Localization,
  planning, navigation, and offline view reject a missing or changed artifact.
  Their ROS parameter YAML is generated runtime output, not a second
  human-edited configuration source.
- The current deployment profile declares `red_home`, `blue_home`, and
  `objective` as required sentry mission roles. The reference MCU code defines
  `team_color=false` as red and `team_color=true` as blue. Goal definition is
  collision checked against the padded footprint and paired Nav2 map. Mission
  validation fails until all declared roles exist. No current component uses
  these points to send a Nav2 goal or movement command.
- The ROS 2 Humble image builds on ARM64.
- Compose supplies NVIDIA devices and Odin1 USB access.
- `ultraviolet_odin1_nav` is the project ROS package.
- `rm_decision_interfaces` preserves the reference sentry referee and control
  message contract. `ultraviolet_referee_sim` publishes explicit robotless
  referee scenarios. `ultraviolet_mission_manager` implements the reference
  center-attack decision gates with freshness and duplicate-source faults. It
  publishes only `/mission/state`. These packages have no serial or motion
  interface.
- `odin_ros_driver` is a pinned third-party package.
- The Odin driver, navigation package, referee interfaces, referee simulator,
  and mission manager build. The complete project ROS test run passed 197
  tests with no errors or failures; four tests were skipped.
- GitLab CI builds and tests the four project packages in the official ROS 2
  Humble base image. Hardware, NVIDIA, USB, and Odin checks stay on the Jetson.
- Setup applies a patch that makes the driver use its `config_file` parameter.
- The public scripts are `setup.sh`, `setup-remote-desktop.sh`,
  `setup-systemd-launcher.sh`, `odin-service.sh`, `preflight.sh`, `build.sh`,
  `run.sh`,
  `save-map.sh`, `plan-path.sh`, `run-referee-sim.sh`,
  `set-mission-goal.sh`, `check-referee-sim.sh`, `set-game-state.sh`,
  `set-robot-state.sh`, `run-mission-sim.sh`, `check-mission-sim.sh`,
  `run-sim.sh`, `run-autoaim.sh`, and `run-autoaim-docker.sh`.
- The `sentry_sim` package simulates the Sentry, the arena, and the Odin1 in
  Gazebo Harmonic. Proposed ADR 0031 runs it in a separate
  `robomaster-nav:humble-sim` image; the hardware image is unchanged. On arm64
  the image builds `ros_gz` from source because OSRF publishes no arm64
  `ros-humble-ros-gzharmonic` packages. The simulated Odin1 is on the yaw
  turret at the `shanghai_sentry.yaml` mount. It is a 240 by 180 GPU lidar
  with a 120 by 90 degree FOV, 0.20 m to 30 m range, and 15 Hz rate. It
  publishes `/odin1/cloud_raw` in `lidar` and ground-truth `/robot/odometry`
  on ROS domain 42. `gazebo_bridge.launch.py` loads `gazebo_bridge.yaml`;
  Gazebo source topics and TF behavior are unchanged. A passive Part 2 checker
  validates cloud and odometry interfaces. Tests check the bridge contract and
  the mount against the profile. Live Linux/AGX acceptance remains required.
  See [Sentry and Odin1 simulation](../simulation/ODIN1_SIM.md).
- The `sentry_autoaim_sim` package is a second simulation stack. It runs
  CV_Detection's real tracker, processor and aim solver (branch
  `gazebo-sim-CV`, checked out next to this repository or at
  `CV_DETECTION_DIR`) against a simulated moving armor plate, and scores each
  run. It has two entry points with the same commands and arguments:
  `scripts/run-autoaim.sh` natively, which needs ROS 2 Humble and Gazebo
  Harmonic on the host, and `scripts/run-autoaim-docker.sh`, which runs that
  same script in the `autoaim` stage of `docker/Dockerfile.sim` on any host
  with Docker (proposed ADR 0032). The container build uses
  `ros_ws/docker_autoaim`; results stay on the host in `~/sentry_autoaim_runs`.
  See [auto-aim simulation](../../ros_ws/src/sentry_autoaim_sim/README.md).
- Simulation ground truth is published, not reconstructed. Gazebo's TF and
  `/robot/odometry` are exact for every link, and proposed ADR 0033 adds
  `/sim/armor_truth` (`vision_msgs/Detection3DArray`, one identified entry per
  armor panel, simulation time) for the target's armor panels.
  `aim_truth_eval.py` measures the production aim solution against it in
  degrees and in metres; `aim_metrics.py` stays the scorer that writes the run
  CSVs. The simulated target has one armor panel, so the array has one entry.
- One interactive controller drives a running auto-aim simulation, either in
  the launch terminal itself (`run --control`, which puts the launch in the
  background with its output in a log file under the run directory) or attached
  to a running simulation from a second terminal (`control`).
  It drives the Sentry on `/cmd_vel`, the target on `/aim_target/cmd_vel`, and
  switches the target's trajectory and pause through the `trajectory` and
  `paused` parameters of `aim_target_driver.py`, which stays the only publisher
  of the target's joint commands. `drive` and `drive-target` are unchanged.
  `gimbal_mode` and the auto-aim stack stay launch-time: `gimbal_mode` selects
  the gimbal yaw joint in the spawned model and is cached by three other nodes.
- Both simulation stacks take `standalone:=false`, which gives up the shared,
  one-per-machine pieces (Gazebo world and server, robot spawn,
  `robot_state_publisher`, `/clock` in the bridge, RViz, chase camera,
  `kill_stale`) so they can later run inside one master launch. No master launch
  exists yet. The resolution rules are in `sentry_sim/components.py` and
  `sentry_autoaim_sim/components.py`, which are unit-tested without Gazebo.
- The run modes are mapping, saved-map localization, planner-only operation,
  standard navigation, offline map view, and odometry. Hardware modes can
  start local RViz.
- The optional systemd launcher keeps one headless hardware mode active after
  an operator connection closes. Installation leaves it unconfigured,
  inactive, disabled at boot, and without automatic restart. It delegates all
  mode logic to `run.sh`. Managed modes use deterministic container names so
  systemd can wait for clean Docker removal during stop. See ADR 0027.
- Passive preflight and the active Odin1 probe work on the verified Orin Nano.
  Other ARM64 Jetsons continue past model detection with an unverified-platform
  warning so their actual host and hardware requirements can be tested.
- Local RViz works through the Jetson X11 and NVIDIA OpenGL stack.
- Optional Foxglove visualization runs in the ROS container and publishes
  host port 8765 only on Jetson localhost. It exports a small topic allowlist.
  Planning and navigation accept only `/foxglove/goal_pose`; services,
  parameters, assets, arbitrary publication, and velocity topics are disabled.
  The image pins Foxglove Bridge `3.4.3-2jammy.20260725.213251`. See ADR 0026.
- The optional remote desktop uses XRDP through an SSH tunnel and a separate
  XFCE session. It does not change the physical NVIDIA GNOME desktop or a
  user's `.xsessionrc`. See ADR 0025.
- The 2026-08-16 XRDP reference test opened the saved
  `room_nav_test_02` map and 60,115-point source cloud in RViz without an Odin.
  XRDP used Mesa `llvmpipe`. RViz consumed approximately three CPU cores and
  exited with `SIGSEGV` during shutdown after the other ROS processes stopped
  cleanly. Use XRDP RViz only for short inspections.
- The container includes the released ROS 2 Humble Nav2 packages.
- Planner-only mode starts Nav2 Planner Server and BT Navigator with NavFn.
  Its global costmap
  combines the static map, split Odin obstacle and clearing clouds, and
  inflation. An activation gate waits for `map -> base_footprint` before it
  starts the planner lifecycle.
- The RViz **Nav2 Goal** tool starts a `NavigateToPose` action that uses the
  project preview behavior tree. The tree requests `ComputePathToPose` at 1 Hz,
  publishes valid results on `/plan`, and stays active until cancellation.
- `plan-path.sh` remains a one-time `ComputePathToPose` diagnostic.
- Planner-only mode does not start Controller Server, behavior servers,
  Velocity Smoother, Collision Monitor, or any velocity publisher.
- A controller-free integration smoke test kept the preview goal executing,
  measured `/plan` at 0.97 Hz, accepted cancellation, and found no `cmd_vel`
  topic. The test used a saved map and static test transforms, not the Odin.
- Navigation mode uses Nav2's standard `NavigateToPose` behavior tree. It
  starts Planner Server, Controller Server, Smoother Server, Behavior Server,
  BT Navigator, Waypoint Follower, Velocity Smoother, and Collision Monitor
  after Odin localization is ready.
- The default behavior tree updates the global path at 1 Hz. DWB uses a live
  rolling local costmap. Both costmaps use `/odin1/cloud_obstacles` only for
  marking and `/odin1/cloud_clearing` only for ray clearing.
- The live obstacle filter uses best-effort depth-one QoS and classifies only
  the newest pending cloud at 5 Hz. Intermediate frames are intentionally
  replaced so Nano CPU load cannot turn into a queue of stale clouds. See ADR
  0029.
- Navigation commands pass through `/cmd_vel_nav`, `/cmd_vel_smoothed`, and
  Collision Monitor before `/cmd_vel`. The opt-in MCU adapter forwards the
  final output only when navigation starts with `--enable-chassis`. It clamps
  translation to 0.20 m/s, rotation to 0.35 rad/s, and zeros input after 0.25
  seconds. It also sends zero unless the locally received Collision Monitor
  cloud heartbeat is at most 0.5 seconds old.
- The reference sentry hardware bridge remains external to this project. It
  must be the sole owner of the MCU serial device. The pinned producer, parser,
  and self-test make the code's 39-byte `ST` frame authoritative. The stale
  27-byte prose omitted measured velocities. See ADR 0022.
- Opt-in navigation starts a checksum-pinned copy of that external bridge and
  passes only its radar PTY into the ROS container. The adapter publishes MCU
  command echo on `/mcu/cmd_vel_echo` and freshness on
  `/mcu/bridge_healthy`. See ADR 0028.
- A 2026-08-22 no-actuator bench test sent `(0.10, 0.05, 0.00)` through the
  ROS adapter and external bridge. The connected MCU returned
  `(-0.10, 0.05, 0.00)`, matching its configured X-axis inversion, then
  returned and remained at zero after the 0.25-second ROS watchdog and adapter
  shutdown. This verifies transport and fail-closed behavior, not chassis
  motion or field safety. The board remains on its X `-1`, Y `+1` external
  calibration. The deployment profile makes the Jetson send wire
  `(vx, -vy, wz)` and converts accepted X and Y echoes back to ROS signs. This
  avoids an MCU reflash. A wheels-up one-axis-at-a-time test remains required.
- The mission manager follows `center_attack_simple.xml`: game progress 4 and
  time 0 through 300 permit the match branch; HP 250 or greater and heat 350 or
  less select `objective`. An unhealthy red robot selects `red_home`; an
  unhealthy blue robot selects `blue_home`. Outside the match branch it
  selects standby. Unlike the reference, it faults on stale or duplicate
  sources and has no Nav2 action, pose, TF, `RobotControl`, or velocity
  interface. The reference coordinates remain disabled, non-production
  examples.
- A robotless mission smoke test verified that a healthy running robot selects
  `objective`, an unhealthy red robot selects `red_home`, and an unhealthy
  blue robot selects `blue_home`. The test found no motion interface.
- Two measured lidar-frame self-return lobes are removed from
  `/odin1/cloud_raw` before mapping or Nav2 receives filtered clouds. Their
  medians were approximately `(0.072, 0.181, -0.127)` m and
  `(0.076, 0.173, 0.083)` m. The filter uses two disjoint boxes so it keeps
  nearby returns between and outside the measured lobes. It also removes the
  padded test-robot volume. It classifies points by height in `turret_link`.
  Marking starts 0.04 m above the ground.
- Eight stationary frames measured the current front-center mount. The modeled
  IMU origin is `(0.1524, 0, 0.11544)` m in `turret_link`. The floor-fit residual
  p95 was 0.0173 m. The source values are in
  `config/deployments/current_test_setup.yaml`.
- A project node publishes yaw-only `odom -> base_footprint` and corrected
  `/robot/odometry` from `/odin1/odometry_highfreq`. It also publishes the
  inverse rigid `imu -> turret_link` mount. It does not reparent vendor frames.
- Odin raw clouds use device-uptime stamps. A navigation-only relay publishes
  `/odin1/cloud_obstacles_host_time` for Collision Monitor. The relay preserves
  the obstacle points and `lidar` frame, replaces only the stamp, and permits a
  0.5 second source timeout. Both sides of the relay use depth-one QoS. Both
  costmaps use the device-stamped split clouds.
- A 2026-08-22 live navigation test with chassis output disabled measured the
  host-time obstacle cloud at approximately 4.5 through 5.0 Hz. The largest
  observed inter-frame gap was 0.408 seconds and the message delay was 1
  through 12 ms. The previous 0.5 through 0.98 second stale-source warnings did
  not recur. The filter replaced 58 pending frames instead of processing them
  late.
- Planning and navigation use the 0.3048 m square test footprint, 0.02 m
  padding, and 0.18 m inflation. This profile is not the final independently
  rotating chassis footprint.
- Mapping uses the fixed container name `ultraviolet-odin1-mapping` so the host
  save command can reach the driver's container-local command file.
- Mapping reserves the profile's `runtime/maps/<name>/` directory at startup.
  The save command accepts only the same unbound profile used by that session.
- A completed map directory contains `odin_map.bin`, `source_cloud.pcd`,
  `nav2_map.pgm`, `nav2_map.yaml`, `deployment.yaml`, `resolved_mapping.yaml`,
  `resolved_mount.yaml`, and `metadata.yaml`. Runtime map data stays outside
  Git.
- The Odin `.bin` save completed a hardware test on 2026-07-25.
- The PCD recorder subscribes to `/odin1/cloud_slam`, transforms points to
  `odom`, uses a 5 cm voxel filter, and stops at one million points.
- The PCD writer and reader completed synthetic and hardware round-trip tests.
  The hardware smoke test saved 12,759 finite XYZ points.
- Mapping mode uses a project subclass of ROS 2 Humble OctoMap Server 2.3.1.
  Odin retains SLAM, pose estimation, map storage, and relocalization. The
  project changes only point classification and ground-endpoint insertion.
  It consumes `/mapping/cloud_filtered` and publishes the paired Nav2 grid on
  `/mapping/occupancy`.
- The mapping prefilter keeps the original `lidar` header for ray tracing. It
  removes non-finite points, returns closer than 0.20 m, the two measured
  self-return lobes, and the padded robot volume. It keeps one point per
  0.075 m voxel, publishes at no more than 2.0 Hz, and drops a frame if fewer
  than 100 points remain.
  The 2.0 Hz limit is for a slow mapping pass.
- The project server classifies input from -0.04 m through +0.04 m in
  calibrated `turret_link` as ground. Ground rays and endpoints become free.
  Points above +0.04 m through +0.50 m can mark occupied endpoints. The stock
  PCL plane fit is disabled. The 2D world projection remains -0.30 m to
  +1.00 m in `odom`; it does not classify the floor.
- Obstacle endpoints must appear in two consecutive mapping scans before they
  become occupied. Same-key or adjacent-key matches allow point jitter. Ground
  and clear rays update immediately. This replaces the ineffective upstream
  OctoMap 2.3.1 speck filter. See
  [ADR 0024](../decisions/0024-confirm-obstacle-endpoints-across-mapping-scans.md).
- OctoMap uses 0.1 m resolution and a 5.0 m sensor range. It publishes a
  non-latched internal grid on `/mapping/occupancy_volatile`. A project relay
  retains only the latest 2D grid on `/mapping/occupancy` for RViz and Nav2 Map
  Saver. The 0.075 m per-frame voxel reduction and 2.0 Hz filter limit control
  processing load. Each saved map contains resolved mapping and mount outputs
  plus a sealed deployment profile.
- A 2026-08-09 live hardware sample had no occupied cell within 0.20 m of
  `base_footprint`. The nearest occupied cell was approximately 0.201 m away
  at a barrier. The base cell remained unknown because the robot body occluded
  it. The 0.20 m cutoff means this sample does not independently verify ground
  rejection. This was a stationary sample; the later `room_nav_test_02` run
  provides the moving-map test.
- A 2026-08-12 run showed that stock PCL ground fitting could still fail with
  the calibrated frame. It marked clear floor in front as occupied. The
  project replaced that fit with deterministic height classification and
  explicit free ground endpoints.
- The corrected stationary hardware run continued for more than four minutes.
  Ten consecutive grids kept all 20 cells in the 0.25 m to 0.75 m front test
  region free. The run retained 79 of 80 repeatedly observed wall or furniture
  cells as occupied. Its filtered grid rate was approximately 1.73 Hz. It had
  no RANSAC, ground-plane, recurring TF, queue, heap, or process errors and
  stopped cleanly. A later stationary session completed save, relocalization,
  and planning checks.
- A later near-field audit found three black cells at the lidar axes outside
  that front test region. They came from a second stable self-return lobe that
  narrowly passed the 0.20 m three-dimensional range check. After the two-box
  filter was enabled, 180 consecutive filtered scans had no near-body obstacle
  endpoint. A fresh map had no occupied cell within 0.30 m of the sensor, all
  20 front test cells were free, and 90 of 94 repeated real obstacle cells
  stayed occupied. See
  [ADR 0020](../decisions/0020-filter-both-odin-self-return-lobes.md).
- A fresh stationary hardware session on 2026-08-12 saved
  `stationary_e2e_20260812`. It produced a 1,170,326-byte Odin map, a 21 by 26
  Nav2 grid, and an 18,368-point source cloud. The unchanged rig relocalized
  in approximately four seconds. `map -> odom` and
  `map -> base_footprint` were stable.
- The sealed profile for that map passed a final stationary planning smoke
  test. Odin relocalized, and `plan-path.sh` returned a 9-pose, 0.53 m path.
  Planning mode exposed no `/cmd_vel` topic. While it held the shared hardware
  lock, a second odometry-mode start was rejected.
- The unbound current-test profile passed a stationary mapping smoke test after
  the final rebuild. The occupancy grid updated at approximately 1.7 Hz. The
  calibrated server used the 0.04 m ground limit, and the input filter used the
  0.20 m Odin minimum range. All processes stopped cleanly without saving a
  map, and the temporary map reservation was removed.
- Planner-only mode used that natural Odin localization. It produced a
  17-pose, 0.97 m path with no `/cmd_vel` topic. A temporary software obstacle
  changed the active preview to a 26-pose, approximately 1.5 m detour. Every
  sampled path pose was free in the saved map and live global costmap. The
  costmap returned to the short route after the test obstacle stopped and the
  layer was cleared.
- A slow moving room session then saved and sealed `room_nav_test_02`. Odin
  relocalized after the sensor was moved from its saved pose. A persistent
  planner-only goal produced a 25-pose, 1.381 m baseline. A physical obstacle
  changed five consecutive 1 Hz replans to the same 17-pose, 1.345 m route.
  The maximum route displacement was 0.208 m and the mean displacement was
  0.132 m. No `/cmd_vel` topic existed.
- The Odin device cloud can lead the standard odometry transform by about
  0.10 seconds. All driver modes enable the pinned driver's 100 Hz extra TF
  publisher. Keep the original device stamps on mapping and costmap clouds.
- A stationary 2026-08-12 comparison loaded six earlier maps with the current
  driver and mount. `mapping_fix_01`, `dynamic_obstacle_test_01`, and
  `raytrace_test` relocalized without movement. `room_01`,
  `stationary_smoke_01`, and `manifold_mapping_smoke_01` did not match during
  their two-minute test windows.
- The three matching earlier maps are not valid planning maps for the current
  0.3048 m square. Their old Nav2 grids put occupied cells under the current
  padded footprint. `mapping_fix_01` could return a 14-pose, 0.81 m centerline
  only by starting in an adjacent free cell; this does not make the footprint
  collision-free. The Odin `.bin` match and the paired Nav2 grid are separate
  acceptance checks.
- Earlier fixed-height tests either left visible floor unknown or marked floor
  voxels occupied. Ground extraction also failed before the current prefilter
  and calibrated base frame were available. Repeated 2 Hz `clear_bbox` calls
  later made OctoMap Server terminate with `SIGSEGV`.
  [ADR 0016](../decisions/0016-use-calibrated-octomap-ground-filtering.md)
  replaced these methods. [ADR 0019](../decisions/0019-use-deterministic-octomap-ground-classification.md)
  replaces its stock PCL ground fit.
- The old PCD point-projection pipeline loaded a map on 2026-08-09, but a room
  test showed that it did not mark enough visible space as free. It is not the
  current save workflow.
- The first moving OctoMap hardware map completed on 2026-08-09. It was
  rejected because its old fixed projection band left too much visible space
  unknown. It predates the calibrated ground-filter pipeline.
- Localization generates a runtime-only mode `2` driver configuration. It
  loads `runtime/maps/<name>/odin_map.bin`. Nav2 Map Server loads the paired
  `nav2_map.yaml` and publishes `/map`. AMCL is not used.
- A hardware test on 2026-07-25 verified `relocalization success!` and a stable
  transform between `map` and `odom`. The test did not include a full Odin1
  power cycle. The pinned driver publishes this TF edge as `odom -> map`.
- A 2026-08-09 room-map test verified relocalization and a stationary
  transform between `map` and `odom`. Its translation and rotation remained
  stable during a ten-second sample. The initial occupancy map verified the
  pipeline but was not navigation quality because the handheld capture
  changed height.
- A 2026-08-09 integrated localization test loaded the paired 64 by 60
  occupancy grid, activated Nav2 Map Server, published `/map`, relocalized with
  the paired Odin map, and shut down cleanly.
- A stationary-only smoke test on 2026-08-09 generated and loaded a new map.
  Odometry and the SLAM cloud were live, but Odin did not report a match or
  publish its localization transform after more than two minutes. The test
  did not establish whether map coverage or lack of motion prevented the
  match.
- A 2026-08-09 planner smoke test loaded the 64 by 60 occupancy map, activated
  Planner Server, and returned a 0.31 m path with four poses. The test used a
  temporary static pose and a test-only 0.10 m radius because the handheld map
  has no cell with the provisional 0.45 m clearance. No `cmd_vel` topic was
  present. A real Odin-localized planning test remains.
- A 2026-08-09 real Odin planning test found that the 0.45 m provisional robot
  radius and 0.65 m inflation radius assigned cost 99 to a free saved-map cell
  at the localized Odin pose. ADR 0013 temporarily used a handheld footprint.
  ADR 0015 supersedes that profile with the mounted square test robot.
- A 2026-08-09 stationary integration smoke test used a temporary static
  transform between `map` and `odom` because Odin did not relocalize without
  motion. The live costmap subscribed to `/odin1/cloud_raw`. It contained 672
  lethal cells while the static map contained 658 occupied cells. An
  RViz-format `/goal_pose` request returned a two-pose path. No `/cmd_vel`
  topic was present. This test verified the data path. It did not verify
  physical obstacle insertion, ray clearing, or natural relocalization.
- A 2026-08-09 standard-navigation smoke test used a temporary static
  transform between `map` and `odom` because the stationary Odin did not
  relocalize. All eight managed Nav2 nodes activated. A `NavigateToPose` goal
  completed, and `/cmd_vel` had zero subscribers. The original Odin cloud had
  three Nav2 consumers: the global costmap, local costmap, and host-time relay.
- The same test found that Collision Monitor rejected Odin device-uptime
  stamps. The host-time cloud relay removed that warning. A synthetic point
  inside the stop zone and a 0.20 m/s test command produced 602 zero output
  commands and no nonzero output. Collision Monitor reported a stop. No
  chassis or motor received a command. All nodes and the Odin driver then
  stopped cleanly.
- A 2026-08-09 calibrated-mount planning start used the real Odin. The device
  relocalized, `odom -> base_footprint` was live, both split clouds reached the
  global costmap, and Planner Server activated. One sample kept 8,217 marking
  points and 29,358 clearing endpoints. A 100-frame average rejected 38,316
  floor/height points and 2,335 robot/self points per raw frame.
- The same test found that `mapping_fix_01` stores occupancy 100 at the new box
  center before the live obstacle layer is applied. The Odin origin one 0.1 m
  cell forward was free. Do not use this old map to accept the square robot.
  Make a new map with the unchanged mount and enough free space for the box.
- Firmware archives stay in ignored `runtime/firmware/`.
- Preflight checks the local firmware archive hashes.
- The project pins Manifold driver tag `v0.14.0` at commit
  `6f993ccc4ccad9395bfc68bc3235f993d83c4fe6`. Preflight also verifies the ARM
  host SDK checksum. This release contains Manifold's SDK USB memory-leak fix.
- Driver `v0.14.0` passed short odometry, mapping, and localization starts on
  2026-08-09. The captured mapping shutdown had no heap-corruption message.
  The vendor process needed `SIGTERM` after the five-second ROS launch grace
  period. USB stayed connected, and the next mode started successfully.

Do not assume that a feature branch is merged because it exists locally.

## Verified Odin1 state

A hardware test on 2026-08-09 reported these versions:

```text
ROS driver: 0.14.0
SoC:        0.13.1
Daemon:     0.6.1
SLAM:       0.12.1
Kernel:     5.10.209
MCU:        1.5.2
USB:        3.2
```

Odometry mode publishes IMU, odometry, raw point cloud, and TF data. Mapping
mode also publishes the SLAM cloud.

Driver v0.14.0 publishes `odom -> imu -> lidar`. Raw clouds use `lidar`. IMU
and vendor odometry messages use `imu`. The project keeps these frames and adds
`turret_link`, yaw-only `base_footprint`, and `/robot/odometry` for Nav2.
Earlier project documents recorded the old frame names.

One 2026-07-25 shutdown test caused the Odin1 USB device to disappear from the
host. The kernel reported only a USB disconnect. Power-cycle and reconnect the
Odin1 if preflight cannot find `2207:0019` after a driver shutdown. The cause
is not established.

Manifold documents slight point-cloud noise and inaccurate NTP time in firmware
`0.13.1`. This project has not measured these two conditions.

For more test data, read the [Odin1 guide](../bringup/ODIN1.md).

## Container decision

The driver documents ROS 2 Humble on Ubuntu 22.04. The host uses Ubuntu 24.04.
The project therefore runs Humble in a container. This environment works on
the target Jetson. See [ADR 0002](../decisions/0002-ros-container-baseline.md).

## Open questions

- Does calibrated ground filtering remain stable on sloped or uneven floor?
- Does driver `v0.14.0` remain free of heap errors during long and repeated
  runs?
- Does localization produce a stable transform between `map` and `odom` after
  a full restart?
- How will the drive controller measure turret yaw?
- Does the calibrated floor filter keep the live robot cell free during a
  moving planning test?
- Which swept footprint will the independently rotating competition chassis
  use?
- Which obstacle-memory or tracking design can handle fast opponent robots?
- Which DWB limits and critic weights work with the final holonomic chassis?
- What measured stop zone and stopping distance does Collision Monitor need?
- Why did Nav2 Map Server report one ImageMagick `SIGSEGV` during an integrated
  planning shutdown? The Odin driver and the other nodes stopped cleanly.
- Does the robot firmware implement the pinned 39-byte `ST` frame, axes, and
  watchdog timing?
- Which referee and bridge-health conditions will authorize a future mission
  manager to send a previewed goal to normal navigation?

Answer these questions with small tests. Add a decision record when the answer
changes the long-term design.
