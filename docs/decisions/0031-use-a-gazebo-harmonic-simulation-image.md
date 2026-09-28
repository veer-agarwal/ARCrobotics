# 0031: Use a Gazebo Harmonic Simulation Image

- Status: proposed
- Date: 2026-09-27
- Extends: 0002

## Context

The team must show the Sentry and Odin1 in Gazebo before it validates
navigation in simulation. The simulation must run on the Sentry's Jetson AGX
Orin. Developers also build it on x86_64 workstations.

The `sentry_sim` package contains the Sentry model, the arena, and the
simulated Odin1. It targets ROS 2 Humble with Gazebo Harmonic (`gz-sim` 8)
through `ros_gz`.

ADR 0002 uses one ROS 2 Humble container for the driver, mapping, and RViz.
That image has no simulator.

## Decision

Build a separate `robomaster-nav:humble-sim` image from
`docker/Dockerfile.sim`. It starts from the official
`ros:humble-ros-base-jammy` image. It adds Gazebo Harmonic from the OSRF
package repository and the ROS packages that `sentry_sim` needs. It does not
build on the hardware image, so the simulator does not depend on
hardware-only packages such as the pinned Foxglove bridge.

OSRF publishes `ros-humble-ros-gzharmonic` for amd64 only. On arm64, the image
builds the same `ros_gz` release (0.244.12) from source with
`GZ_VERSION=harmonic`.

`compose.sim.yaml` adds the `sim` service. That service has no USB device, has
NVIDIA graphics capabilities for the GPU lidar, and uses ROS domain 42 by
default. `scripts/run-sim.sh` starts the `sentry_sim` launch file in it.

The Odin1 mount in the simulation must equal `odin1.body_to_imu` in the
selected deployment profile. `sentry_sim/test/test_odin1_mount.py` checks it.

## Alternatives

- Add Gazebo to `docker/Dockerfile`. Rejected because every hardware Jetson
  would download and store the simulator.
- Gazebo Fortress, the default Humble pairing. Rejected because `sentry_sim`
  uses Harmonic plugins, messages, and sensor tags. A port would rewrite the
  Sentry model.
- Install Harmonic on each host without Docker. Rejected because the Jetson
  host uses Ubuntu 24.04 and ADR 0002 keeps ROS off the host.

## Effects

- The hardware image and its workflow do not change.
- The sim image cannot run the Odin driver, Nav2, or the project filters.
  Nav2 in simulation needs those packages added later.
- The first arm64 image build compiles `ros_gz` and takes longer.
- Simulated and hardware ROS graphs stay separate unless a developer sets
  the same domain ID.

## Open risks

- The arm64 `ros_gz` source build and Harmonic GPU lidar rendering on the AGX
  Orin through the Jetson NVIDIA OpenGL stack are not yet verified.
- The factory `imu -> lidar` extrinsic is not in Git. The model uses identity.
- The simulated cloud is on `/odin1/points`. The real driver publishes
  `/odin1/cloud_raw`. The project filters must use `input_topic:=/odin1/points`
  against the simulation.
- The simulated TF tree and odometry differ from the real driver's
  `odom -> imu -> lidar` tree. Nav2 in simulation needs an adapter.
