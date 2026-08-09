# Project Context for Agents

This file contains current project facts. Last review: 2026-08-09.

## Project purpose

The NYU ARC Controls Subteam maintains this project for Team Ultraviolet. The
project supports RoboMaster navigation. It is also a training project.

Teach by default. Implement only after a clear request.

## Hardware

- Jetson Orin Nano Developer Kit, 8 GB
- ARM64 architecture
- Ubuntu 24.04.4 host
- NVIDIA Jetson Linux R39.2
- Docker Engine, Compose, and NVIDIA Container Toolkit on the host
- ROS 2 Humble in an Ubuntu 22.04 container
- Manifold Tech Odin1 on USB 3.2

ROS 2 is not installed on the host. Host versions can change after an update.
Check them before you depend on an exact version.

## Localization design

The Odin1 supplies odometry, SLAM point clouds, mapping, and future saved-map
localization. The design does not use wheel encoder odometry.

The Odin1 will attach to the yaw-only turret. The turret is the navigation
body. The mecanum or X-drive chassis can rotate below it.

The future drive controller must transform turret-frame velocity commands to
the chassis frame. That controller is not in the current milestone. See
[ADR 0001](../decisions/0001-turret-navigation-frame.md).

## Current milestone

Use the Jetson and Odin1 as a handheld rig. Complete these tests:

1. Publish ROS 2 sensor and pose topics.
2. Publish a correct TF tree.
3. Build and save a room map.
4. Start localization with the saved map.

All four tests are complete for the Odin `.bin` map in one powered session.
Live mapping streams, PCD capture, and paired Nav2 map generation work. A
full-power-cycle localization test remains. Nav2 motion and robot control are
future work.

## Current repository state

- The GitLab integration branch is `main`.
- Current workflow work is on `nav2-scaffolding`.
- The ROS 2 Humble image builds on ARM64.
- Compose supplies NVIDIA devices and Odin1 USB access.
- `ultraviolet_odin1_nav` is the project ROS package.
- `odin_ros_driver` is a pinned third-party package.
- Both packages build.
- Setup applies a patch that makes the driver use its `config_file` parameter.
- The public scripts are `setup.sh`, `preflight.sh`, `build.sh`, `run.sh`, and
  `save-map.sh`.
- The run modes are named mapping, saved-map localization, offline map view,
  and odometry. Mapping and localization can start local RViz. Offline map
  view shows the paired occupancy map and PCD.
- Passive preflight and the active Odin1 probe work on the target Jetson.
- Local RViz works through the Jetson X11 and NVIDIA OpenGL stack.
- The container includes the released ROS 2 Humble Nav2 packages.
- An initial Nav2 parameter file uses the observed Odin1 frames and topics.
- No project launch starts Nav2 planning or control servers yet.
- The Nav2 robot radius and velocity limits are provisional and untested.
- Mapping uses the fixed container name `ultraviolet-odin1-mapping` so the host
  save command can reach the driver's container-local command file.
- Named mapping reserves `runtime/maps/<name>/` at startup. The save command
  accepts only the active session name.
- A completed map directory contains `odin_map.bin`, `source_cloud.pcd`,
  `nav2_map.pgm`, `nav2_map.yaml`, `map_generation.yaml`, and `metadata.yaml`.
  Runtime map data stays outside Git.
- The Odin `.bin` save completed a hardware test on 2026-07-25.
- The PCD recorder subscribes to `/odin1/cloud_slam`, transforms points to
  `odom`, uses a 5 cm voxel filter, and stops at one million points.
- The PCD writer and reader completed synthetic and hardware round-trip tests.
  The hardware smoke test saved 12,759 finite XYZ points.
- The map-save command converts the PCD to a trinary Nav2 occupancy map. The
  first values match Manifold's converter: 0.1 m resolution, a -0.1 m to
  +0.1 m obstacle band, and 1.0 m padding.
- A hardware test on 2026-08-09 saved 3,853 points and generated a 43 by 46
  cell map. Nav2 Map Server loaded it. Only 16 cells were occupied. The test
  verified the pipeline, not map quality or the height band.
- Localization generates a runtime-only mode `2` driver configuration. It
  loads `runtime/maps/<name>/odin_map.bin`. Nav2 Map Server loads the paired
  `nav2_map.yaml` and publishes `/map`. AMCL is not used.
- A hardware test on 2026-07-25 verified `relocalization success!` and a stable
  `map -> odom`. The test did not include a full Odin1 power cycle.
- A 2026-08-09 room-map test verified relocalization and a stationary
  `map -> odom` transform. Its translation and rotation remained stable during
  a ten-second sample. The initial occupancy map verified the pipeline but was
  not navigation quality because the handheld capture changed height.
- A 2026-08-09 integrated localization test loaded the paired 64 by 60
  occupancy grid, activated Nav2 Map Server, published `/map`, relocalized with
  the paired Odin map, and shut down cleanly.
- A stationary-only smoke test on 2026-08-09 generated and loaded a new map.
  Odometry and the SLAM cloud were live, but Odin did not report a match or
  publish `map -> odom` after more than two minutes. The test did not establish
  whether map coverage or lack of motion prevented the match.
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

The observed dynamic transform is `odom -> odin1_base_link`. Raw clouds use
`odin1_base_link`. IMU messages use `imu_link`.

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

- Which occupancy-map height band works with the final Odin1 mount?
- Does driver `v0.14.0` remain free of heap errors during long and repeated
  runs?
- Does localization produce a stable `map -> odom` after a full restart?
- Which static transforms connect `imu_link`, `odin1_base_link`, and the turret?
- How will the drive controller measure turret yaw?
- Which conservative Nav2 footprint will the robot use?

Answer these questions with small tests. Add a decision record when the answer
changes the long-term design.
