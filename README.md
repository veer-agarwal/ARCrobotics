# Controls Odin1 Nav

This repository contains the ROS 2 environment and infrastructure needed for
autonomous navigation with Nav2. The target hardware is a Jetson Orin Nano
Developer Kit (8 GB) and a Manifold Tech Odin1 Spatial Memory Module. The
Odin1 is the only planned sensor suite for mapping and localization.

This is maintained by the Controls Subteam at NYU ARC: Team Ultraviolet.

## Documentation

- [`AGENTS.md`](AGENTS.md) defines mandatory rules for coding agents.
- [`docs/agents/PROJECT_CONTEXT.md`](docs/agents/PROJECT_CONTEXT.md) records
  durable project context and open questions.
- [`docs/agents/WORKING_AGREEMENTS.md`](docs/agents/WORKING_AGREEMENTS.md)
  defines how developers and agents collaborate.
- [`docs/decisions`](docs/decisions) contains architecture decision records.
- [`docs/bringup/ODIN1.md`](docs/bringup/ODIN1.md) documents Odin hardware
  setup, compatibility, and verified results.
- [`docs/visualization/RVIZ.md`](docs/visualization/RVIZ.md) is the supported
  local Jetson mapping view and troubleshooting guide.
- [`docs/visualization/FOXGLOVE.md`](docs/visualization/FOXGLOVE.md) is the
  supported quick start for viewing live Odin mapping from another PC.

## Current Development Goals

Bring up the Jetson and Odin1 as a handheld rig and verify that it can:

1. publish sensor and pose data;
2. build and save a map of an arbitrary room;
3. relocalize within that saved map; and
4. expose a valid ROS transform tree.

## How to Run

### Build the Docker image

Run the host-side build wrapper:

```bash
./scripts/build-image.sh
```

The wrapper detects the current host user's numeric UID and GID and passes
them to the Docker build. This ensures that files created through the
workspace bind mount belong to the developer on each host rather than to
`root` or a device-specific user ID.

The resulting image is named `robomaster-nav` and tagged `humble-dev`.

### Run the development container

From the repository root on the Jetson host, start an interactive container:

```bash
sudo docker compose run --rm ros
```

Docker Compose mounts the repository at `/workspace` inside the container.
Changes made there are therefore reflected directly in the host repository.
The `--rm` option removes the container after `exit`, but it does not remove
the built image or repository files.

The image only needs to be rebuilt when its Dockerfile or build dependencies
change. The development container can be started repeatedly from the existing
image.

### Import and build the ROS workspace

From the repository root on the Jetson host:

```bash
./scripts/import-dependencies.sh
./scripts/build-workspace.sh
```

The import wrapper checks out the exact Manifold driver revision recorded in
`ros_ws/dependencies.repos`. The build wrapper serializes compilation to keep
memory usage predictable on the 8 GB Jetson.

### Run the minimal Odin driver

After completing the one-time udev setup described in the
[Odin1 bring-up guide](docs/bringup/ODIN1.md):

```bash
./scripts/run-odin.sh
```

This starts the Odin in odometry mode for a low-overhead communication and
pose check. Stop it with `Ctrl+C`.

### Run handheld mapping

Keep the Odin stationary while it starts, then run:

```bash
./scripts/run-odin-mapping.sh
```

This selects the Odin's onboard mapping mode and stores future map output
under the ignored `runtime/maps/` directory. Mapping streams have been
verified, but map saving and relocalization have not.

See the [RViz visualization guide](docs/visualization/RVIZ.md) for the
saved display layout and mapping diagnostics.

### Run mapping with local RViz

From a terminal opened on the Jetson graphical desktop:

```bash
./scripts/run-odin-rviz.sh
```

This single command starts the container, Odin mapping, and the preconfigured
RViz view. Do not enter the development container first. Keep the Odin
stationary until the terminal reports that the device is ready, then move the
handheld rig slowly. Stop the complete session with `Ctrl+C`.

Follow the [local RViz guide](docs/visualization/RVIZ.md) for first-time
initialization, interpreting the displays, and troubleshooting.

### Run mapping with remote Foxglove visualization

Start onboard Odin mapping and the read-only visualization bridge:

```bash
./scripts/run-odin-foxglove.sh
```

On a separate PC on the same trusted network, connect Foxglove to:

```text
ws://JETSON_IP:8765
```

Follow the [Foxglove mapping guide](docs/visualization/FOXGLOVE.md) for the
one-time build, finding the Jetson address, configuring the 3D panel, and
troubleshooting the connection.

## Status

The ROS 2 image, GPU runtime, USB access, vendor driver build, firmware
compatibility, project-owned configuration, odometry streams, mapping streams,
initial TF output, and local GPU-accelerated RViz view are verified on the
Jetson and Odin1. The next hardware milestone is to walk a small room-scale
loop, save the resulting map, and verify relocalization after restarting the
device.
