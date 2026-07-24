# Controls Odin1 Nav

This repository will contain the ROS2 enviorment and infra needed for Autonomous Navigation with Nav2. The target hardware is a Jetson Orin Nano Developer Kit (8 GB), as well as a Manifold Tech Odin1 Spatial Memory Module. The Odin1 is an external SLAM module, and is the only suite of sensors that will be used for mapping and localization.

This is maintained by the Controls Subteam at NYU ARC: Team Ultraviolet.

## Documentation

- [`AGENTS.md`](AGENTS.md) defines mandatory rules for coding agents.
- [`docs/agents/PROJECT_CONTEXT.md`](docs/agents/PROJECT_CONTEXT.md) records
  durable project context and open questions.
- [`docs/agents/WORKING_AGREEMENTS.md`](docs/agents/WORKING_AGREEMENTS.md)
  defines how developers and agents collaborate.
- [`docs/decisions`](docs/decisions) contains architecture decision records.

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

## Status
