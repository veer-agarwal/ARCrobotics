# Controls Odin1 Nav

This project provides ROS 2 software for an NVIDIA Jetson Orin Nano and a
Manifold Tech Odin1. It supports Odin1 odometry, mapping, map saving, saved-map
localization, and local RViz. Nav2 motion is future work.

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

This command installs the Odin1 USB rule, builds the ROS image, imports the
pinned driver, applies its patch, and builds the ROS workspace. Reconnect the
Odin1 if it was connected during setup.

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

### 3. Make and save a map

Choose the map name before you start. Start headless mapping:

```bash
./scripts/run.sh mapping test_room
```

Start mapping with local RViz from a Jetson desktop terminal:

```bash
./scripts/run.sh mapping test_room --visualize
```

Keep the Odin1 stationary during startup. Move it slowly after the driver says
`Device ready and streams activated`.

Keep mapping open. In a second host terminal, run:

```bash
./scripts/save-map.sh test_room
```

Wait for `Map transfer completed`. Then stop mapping with `Ctrl+C`. The save
command stores these ignored runtime files:

- `runtime/maps/test_room/odin_map.bin`: proprietary Odin localization map
- `runtime/maps/test_room/source_cloud.pcd`: viewable voxel-filtered XYZ cloud
- `runtime/maps/test_room/nav2_map.pgm`: 2D occupancy image for Nav2
- `runtime/maps/test_room/nav2_map.yaml`: Nav2 map metadata and origin
- `runtime/maps/test_room/map_generation.yaml`: converter settings for this map
- `runtime/maps/test_room/metadata.yaml`: map-pair metadata

The commands do not overwrite an existing map name.

### 4. Inspect a saved map

Run this command from a Jetson desktop terminal. The Odin1 is not required.

```bash
./scripts/run.sh view-map test_room
```

RViz shows the 2D Nav2 occupancy map and its source PCD in the `map` frame.
Old maps saved before paired map generation do not support this command.

### 5. Localize in the saved Odin map

Place the Odin1 near the original mapping path and orientation. Start it
stationary. Then run:

```bash
./scripts/run.sh localization test_room --visualize
```

The driver prints `relocalization success!` and publishes `map -> odom` after
it matches the environment. Nav2 Map Server publishes the paired occupancy
map on `/map`. This mode does not run AMCL or Nav2 motion servers. Read the
[Odin1 guide](docs/bringup/ODIN1.md) for test limits.

### Odometry diagnostic

```bash
./scripts/run.sh odometry
```

## Rebuild after a change

Use this command after a change to ROS source, launch files, or configuration:

```bash
./scripts/build.sh
```

Use `./scripts/setup.sh` after a Dockerfile or image dependency change. A
driver pin or driver patch change needs separate migration instructions.

The Docker image installs Nav2 from the ROS 2 Humble package repository. Run
scripts do not install packages or change the image.

## Public scripts

- `setup.sh`: Set up the complete project environment.
- `preflight.sh`: Check the environment and the Odin1.
- `build.sh`: Build the ROS workspace.
- `run.sh`: Start mapping, localization, offline map view, or odometry.
- `save-map.sh`: Save the active Odin map and generate its Nav2 map.

Run `./scripts/run.sh --help` to show its modes. This action does not start the
Odin1.

## Documentation

- [New Jetson](docs/bringup/NEW_JETSON.md): Install and deploy the project.
- [Odin1](docs/bringup/ODIN1.md): Use maps and the hardware interfaces.
- [RViz](docs/visualization/RVIZ.md): Inspect live and recorded data.
- [Firmware](docs/firmware/ODIN1_UPGRADE.md): Use the firmware update policy.
- [Project context](docs/agents/PROJECT_CONTEXT.md): Read the current facts.
- [Decisions](docs/decisions): Read the architecture records.
- [Agent guide](AGENTS.md): Follow the agent rules.

## Current status

The container, GPU runtime, USB access, driver, firmware, odometry, mapping,
map saving, TF, local RViz, and Nav2 packages work on the target hardware. The
project has hardware-verified saved-map localization and paired Nav2 map
generation. Localization starts Nav2 Map Server without AMCL. The first
occupancy map was an infrastructure test, not an arena-quality map. Nav2
planning and motion servers are not started. The next milestone is a
planner-only Nav2 test.
