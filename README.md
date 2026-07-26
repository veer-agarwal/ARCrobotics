# Controls Odin1 Nav

ROS 2 infrastructure for mapping, localization, and future Nav2 integration
on an NVIDIA Jetson Orin Nano with a Manifold Tech Odin1 Spatial Memory
Module. The Odin1 is the only planned mapping and localization sensor.

This project is maintained by the Controls Subteam at NYU ARC: Team
Ultraviolet.

## Start here

Run all project scripts on the Jetson host from the repository root. Do not
enter the development container first.

Docker Engine, Docker Compose, and the NVIDIA Container Toolkit must already
be installed on the Jetson.

### First-time setup

Run once after cloning the repository:

```bash
./scripts/setup.sh
```

This installs the scoped Odin USB permission rule, builds the ROS image using
your host UID and GID, imports the pinned vendor driver, applies the required
compatibility patch, and builds the ROS workspace. Reconnect the Odin after
setup if it was already plugged in.

### Run the preflight checklist

With the Odin powered and connected over USB 3, run:

```bash
./scripts/preflight.sh
```

Every required environment and hardware check is reported as `PASS`, `WARN`,
or `FAIL`. For an explicit live driver handshake that does not modify
firmware, run `./scripts/preflight.sh --probe-odin`.

### Start mapping

For headless mapping:

```bash
./scripts/run.sh mapping
```

To open the saved RViz diagnostic view as part of the same mapping launch, run
from a Jetson graphical desktop terminal:

```bash
./scripts/run.sh mapping --visualize
```

Keep the Odin stationary until the terminal reports that its streams are
active. Then move the handheld rig slowly. Press `Ctrl+C` to stop the complete
session and release the device. See the
[RViz mapping guide](docs/visualization/RVIZ.md) for diagnostics.

## Other run modes

The same run command exposes every supported operating mode:

```bash
./scripts/run.sh odometry  # Minimal odometry-only hardware diagnostic
```

Saved-map relocalization is the next planned mode and is not yet exposed by
`run.sh`. The Odin treats this as localization against a frozen map, not as
continued SLAM that modifies the saved map.

## Rebuild after ROS changes

After editing project launch files, ROS configuration, or ROS source, run:

```bash
./scripts/build.sh
```

Rerun `./scripts/setup.sh` instead when the Dockerfile or image dependencies
change. A pinned vendor revision or vendor patch change must include dedicated
migration instructions because the existing patched checkout cannot be
replaced safely as an ordinary rebuild.

## Script contract

Only these host-side scripts are public entry points:

- `setup.sh`: initialize the complete environment and rebuild its image;
- `preflight.sh`: verify the environment and connected hardware without
  changing firmware;
- `build.sh`: rebuild the ROS workspace from the existing environment; and
- `run.sh mapping [--visualize]` or `run.sh odometry`: start one supported
  Odin operating mode.

Running `./scripts/run.sh` without a mode prints the available modes without
starting hardware.

## Documentation

- [`docs/bringup/NEW_JETSON.md`](docs/bringup/NEW_JETSON.md) is the complete
  new-device and code-redeployment sequence.
- [`docs/bringup/ODIN1.md`](docs/bringup/ODIN1.md) records hardware setup,
  compatibility, verified ROS interfaces, and driver limitations.
- [`docs/visualization/RVIZ.md`](docs/visualization/RVIZ.md) covers the
  supported local mapping view.
- [`docs/firmware/ODIN1_UPGRADE.md`](docs/firmware/ODIN1_UPGRADE.md) records
  the guarded firmware recovery path and archive checksums.
- [`docs/agents/PROJECT_CONTEXT.md`](docs/agents/PROJECT_CONTEXT.md) records
  durable project state and open questions.
- [`docs/decisions`](docs/decisions) contains architecture decision records.
- [`AGENTS.md`](AGENTS.md) defines mandatory rules for coding agents.

## Current milestone

The container, GPU runtime, USB access, pinned driver, compatible firmware,
odometry streams, mapping streams, TF output, and optional local RViz view
have been verified on the Jetson and Odin1. The next hardware milestone is
saving an Odin-native map and verifying relocalization after a device restart.
