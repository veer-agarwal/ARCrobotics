# Project Context for Agents

This document records durable facts and current project state. It should help
an agent become useful without guessing or rediscovering settled context.

Last reviewed: 2026-07-24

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
- The Odin is visible from the container and completes a driver version
  handshake.
- Firmware `0.8.0` is too old for the pinned driver. The official 0.13.1
  updater reproducibly fails before commit while starting its required
  `db.bin` transfer. See
  [`../bringup/ODIN1.md`](../bringup/ODIN1.md).

## Environment baseline

The project uses an Ubuntu 22.04 / ROS 2 Humble container because the
Odin1 vendor driver documents that combination. The Jetson host's Ubuntu 24.04
release would otherwise favor ROS 2 Jazzy.

The image and container runtime have been verified on the target Jetson. See
[`../decisions/0002-ros-container-baseline.md`](../decisions/0002-ros-container-baseline.md).

## Important open questions

- What official patch or intermediate firmware path will upgrade this Odin
  from firmware `0.8.0` to `0.13.1`?
- What exact frames and topic names does the installed Odin1 driver version
  publish?
- How will vendor map files, ROS occupancy maps, and runtime recordings be
  stored without bloating Git?
- Will RViz run locally on the Jetson, remotely on another workstation, or
  through a containerized display path?
- What turret yaw measurement and lower-level controller will later convert
  turret-frame commands into chassis commands?
- What final conservative collision footprint will Nav2 use?

Resolve these through small experiments and new decision records rather than
assumptions.
