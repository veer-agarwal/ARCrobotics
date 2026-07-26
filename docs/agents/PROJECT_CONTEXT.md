# Project Context for Agents

This document records durable facts and current project state. It should help
an agent become useful without guessing or rediscovering settled context.

Last reviewed: 2026-07-25

## People and purpose

The repository is maintained by the Controls Subteam at NYU ARC: Team
Ultraviolet. It supports a RoboMaster navigation project and is intentionally
being built as a teaching exercise. The developer wants to understand and
personally implement infrastructure, ROS, and container concepts.

Agents should therefore coach by default and implement only when explicitly
asked.

## Known platform

- NVIDIA Jetson Orin Nano Developer Kit, 8 GB
- ARM64/aarch64
- Host observed during initial setup:
  - Ubuntu 24.04.4 LTS
  - NVIDIA Jetson Linux R39.2
  - Docker Engine and Docker Compose installed
  - NVIDIA Container Toolkit package installed
  - ROS 2 not installed on the host
- Manifold Tech Odin1 Spatial Memory Module is physically connected over
  USB 3.2.

Host observations can become stale after system updates. Verify them before
depending on exact versions.

## Localization model

The Odin1 is expected to provide onboard odometry, SLAM point clouds, mapping,
and relocalization. The design does not currently plan to fuse wheel encoders
or separate wheel odometry.

The Odin1 will be rigidly mounted to the yawing part of the turret. The turret
does not pitch and is the chosen navigation body. The mecanum or X-drive
chassis can rotate continuously beneath it.

For later drive integration, velocity commands expressed in the turret frame
will need to be transformed using the turret-to-chassis yaw before wheel
kinematics are applied. That controller is outside the current milestone.

See
[`../decisions/0001-turret-navigation-frame.md`](../decisions/0001-turret-navigation-frame.md).

## Current milestone

Set up a reproducible ROS 2 development environment, then use the Jetson and
Odin1 as a handheld rig to verify:

1. ROS 2 sensor and pose topics;
2. a valid transform tree;
3. room-scale mapping and map saving; and
4. relocalization within a saved map.

Nav2 motion, chassis control, and competition behavior are not part of this
milestone.

## Current repository state

- Git repository uses branch `main` with a GitLab remote.
- The Ubuntu 22.04 / ROS 2 Humble image builds on ARM64.
- Docker Compose exposes NVIDIA compute devices and scoped USB access.
- The ROS workspace contains the project-owned `ultraviolet_odin1_nav`
  package and a commit-pinned `odin_ros_driver` dependency.
- Both ROS packages compile, and the project launch/config files install.
- Manifold support helped complete the required intermediate firmware upgrade.
  The device now completes a driver handshake with driver `0.13.0`, SoC
  `0.13.1`, daemon `0.6.1`, SLAM `0.12.1`, kernel `5.10.209`, and MCU `1.5.2`.
- Odometry mode publishes IMU, odometry, raw point cloud, and TF data.
- Mapping mode publishes the onboard SLAM cloud in addition to the core
  streams.
- The observed dynamic transform is `odom -> odin1_base_link`. Raw point
  clouds use `odin1_base_link`, and IMU messages use `imu_link`.
- A small downstream patch makes the vendor ROS 2 executable honor its
  declared `config_file` parameter. The setup script applies it
  reproducibly.
- A local RViz mapping launcher is verified on the Jetson's X11 desktop. It
  renders through NVIDIA OpenGL, subscribes to the SLAM cloud using best-effort
  QoS, and grants then revokes scoped X11 access for the host user.
- The public host-side interface is deliberately limited to `scripts/setup.sh`,
  `scripts/preflight.sh`, `scripts/build.sh`, and `scripts/run.sh`. Supported
  run modes are `mapping [--visualize]` and `odometry`.
- Passive preflight and its explicit active Odin probe are verified on the
  target Jetson. The probe confirms the USB 3 link, compatible version
  handshake, and stream activation without changing firmware.
- Official `0.11.9` intermediate and `0.13.1` final firmware archives are
  staged only in ignored `runtime/firmware/`; preflight validates their local
  SHA-256 checksums. Firmware binaries remain outside Git.
- Map saving and relocalization have not yet been tested. See
  [`../bringup/ODIN1.md`](../bringup/ODIN1.md) for measured results and known
  driver limitations.

## Environment baseline

The project uses an Ubuntu 22.04 / ROS 2 Humble container because the
Odin1 vendor driver documents that combination. The Jetson host's Ubuntu 24.04
release would otherwise favor ROS 2 Jazzy.

The image and container runtime have been verified on the target Jetson. See
[`../decisions/0002-ros-container-baseline.md`](../decisions/0002-ros-container-baseline.md).

## Important open questions

- How will vendor map files, ROS occupancy maps, and runtime recordings be
  stored without bloating Git?
- What files and ROS interfaces does a successful Odin map save produce?
- Can the Odin relocalize reliably in a saved room-scale map after a full
  restart?
- What additional static transforms are required between `imu_link`,
  `odin1_base_link`, and the future turret body frame?
- What turret yaw measurement and lower-level controller will later convert
  turret-frame commands into chassis commands?
- What final conservative collision footprint will Nav2 use?

Resolve these through small experiments and new decision records rather than
assumptions.
