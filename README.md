# Controls Odin1 Nav

This project provides ROS 2 software for an NVIDIA Jetson Orin Nano and a
Manifold Tech Odin1. It supports Odin1 odometry, mapping, and local RViz.
Saved-map localization and Nav2 are future work.

The NYU ARC Controls Subteam maintains this project for Team Ultraviolet.

## Start the system

Run all project scripts on the Jetson host. Run them from the repository root.
Do not enter the ROS container first.

Before setup, install Docker Engine, Docker Compose, and the NVIDIA Container
Toolkit. For a new Jetson, use the [new Jetson guide](docs/bringup/NEW_JETSON.md).

### 1. Set up a new checkout

```bash
./scripts/setup.sh
```

This command does these tasks:

1. Install the Odin1 USB permission rule.
2. Build the ROS image for your user ID.
3. Import and patch the pinned Odin1 driver.
4. Build the ROS workspace.

Reconnect the Odin1 if it was connected during setup.

### 2. Do the preflight check

Power the Odin1. Connect it to a USB 3 port. Then run:

```bash
./scripts/preflight.sh
```

The command reports `PASS`, `WARN`, or `FAIL` for each check. To test a short
driver connection, use:

```bash
./scripts/preflight.sh --probe-odin
```

This probe does not change the firmware.

### 3. Start a mode

Start headless mapping:

```bash
./scripts/run.sh mapping
```

Start mapping and local RViz from a Jetson desktop terminal:

```bash
./scripts/run.sh mapping --visualize
```

Start the odometry diagnostic:

```bash
./scripts/run.sh odometry
```

Keep the Odin1 stationary during startup. Move it only after the driver says
`Device ready and streams activated`. Press `Ctrl+C` to stop the session.

To save the active mapping session, keep mapping open. Run this command from a
second host terminal:

```bash
./scripts/save-map.sh test_room
```

Wait for `Map transfer completed`. Then stop mapping with `Ctrl+C`. The command
does not overwrite an existing map. It stores the Odin map at
`runtime/maps/test_room/odin_map.bin`.

The project does not yet start saved-map localization or create a Nav2
occupancy map. For RViz help, read the
[RViz guide](docs/visualization/RVIZ.md).

## Rebuild after a change

Use this command after a change to ROS source, launch files, or configuration:

```bash
./scripts/build.sh
```

Use `./scripts/setup.sh` after a Dockerfile or image dependency change. A
driver pin or driver patch change needs separate migration instructions.

The Docker image installs Nav2 from the ROS 2 Humble package repository. The
setup script builds that image. Run scripts do not install packages or change
the image.

## Public scripts

- `setup.sh`: Set up the complete project environment.
- `preflight.sh`: Check the environment and the Odin1.
- `build.sh`: Build the ROS workspace.
- `run.sh`: Start `mapping`, `mapping --visualize`, or `odometry`.
- `save-map.sh`: Save the active mapping session with a unique name.

Run `./scripts/run.sh` with no mode to show its help. This action does not
start the Odin1.

## Documentation

- [New Jetson](docs/bringup/NEW_JETSON.md): Install and deploy the project.
- [Odin1](docs/bringup/ODIN1.md): Use the hardware and ROS interfaces.
- [RViz](docs/visualization/RVIZ.md): Inspect a live map.
- [Firmware](docs/firmware/ODIN1_UPGRADE.md): Use the firmware update policy.
- [Project context](docs/agents/PROJECT_CONTEXT.md): Read the current facts.
- [Decisions](docs/decisions): Read the architecture records.
- [Agent guide](AGENTS.md): Follow the agent rules.

## Current status

The container, GPU runtime, USB access, driver, firmware, odometry, mapping
streams, TF, local RViz, and Nav2 packages work on the target hardware. An
initial Nav2 parameter file and an unverified Odin map-save command exist. No
project command starts saved-map localization or Nav2. The next hardware test
must save an Odin1 map and use that map for localization after a restart.
