# Controls Odin1 Nav

ROS 2 mapping, localization, planning, and navigation for an ARM64 NVIDIA
Jetson with a Manifold Tech Odin1. The verified reference is an Orin Nano;
other Jetson models receive a preflight compatibility warning.

Run all commands on the **Jetson host** from the repository root.

## Contents

- [Deploy](#deploy)
- [Configure](#configure)
- [Run](#run)
- [Map](#map)
- [Run after disconnect](#run-after-disconnect)
- [Foxglove](#foxglove)
- [Other scripts](#other-scripts)

## Deploy

New Jetson:

```bash
./scripts/setup.sh
./scripts/preflight.sh --probe-odin
```

Normal code update:

```bash
git pull --ff-only
./scripts/build.sh
./scripts/preflight.sh
```

Use `setup.sh` instead of `build.sh` after an image, driver, or USB-rule
change. See [New Jetson setup](docs/bringup/NEW_JETSON.md) for host packages
and cloning.

## Configure

| Use | Profile path |
|---|---|
| Create a map | `config/deployments/current_test_setup.yaml` |
| Use a saved map | `runtime/maps/<map-name>/deployment.yaml` |

Set a new, unused `map.name` before each mapping session. The source profile
contains these settings:

| Section | Controls |
|---|---|
| `robot` | Footprint and body height |
| `odin1` | Sensor mount, range, and filtering |
| `mapping` | Mapping rate, voxels, and occupancy |
| `nav2` | Inflation, obstacle range, and collision margin |
| `map.name` | Saved map directory name |
| `mission` | Named mission goals |

Do not edit generated files in `runtime/`. `save-map.sh` creates the sealed
profile required by saved-map modes. For every field, see
[Deployment profiles](docs/integration/DEPLOYMENT_PROFILE.md).

## Run

Replace `<map-name>` with the saved map directory.

| Task | Command |
|---|---|
| Test the Odin | `./scripts/run.sh odometry` |
| Create a map | `./scripts/run.sh mapping config/deployments/current_test_setup.yaml` |
| Localize | `./scripts/run.sh localization runtime/maps/<map-name>/deployment.yaml` |
| Preview paths, no velocity | `./scripts/run.sh planning runtime/maps/<map-name>/deployment.yaml` |
| Run Nav2 control | `./scripts/run.sh navigation runtime/maps/<map-name>/deployment.yaml` |
| View a map without Odin | `./scripts/run.sh view-map runtime/maps/<map-name>/deployment.yaml` |

Navigation can publish `/cmd_vel`; planning cannot. Press `Ctrl+C` to stop.
Only one Odin hardware mode can run at a time.

Optional mode flags (see `./scripts/run.sh --help`):

| Flag | Result |
|---|---|
| `--visualize` | Open RViz on the Jetson desktop |
| `--foxglove` | Start the restricted Foxglove bridge |
| `--camera` | Add the high-load RGB mapping diagnostic |

## Map

1. Set a new `map.name` in the source profile.
2. Start mapping:

   ```bash
   ./scripts/run.sh mapping config/deployments/current_test_setup.yaml --foxglove
   ```

3. Move the robot through the area.
4. Keep mapping open. In a second terminal, run:

   ```bash
   ./scripts/save-map.sh config/deployments/current_test_setup.yaml
   ```

5. Wait for `Map transfer completed and deployment profile sealed.`
6. Stop mapping with `Ctrl+C`.

The result is `runtime/maps/<map-name>/deployment.yaml`.

## Run after disconnect

Install once:

```bash
./scripts/setup-systemd-launcher.sh
```

Configure a mode, then start it:

```bash
./scripts/odin-service.sh configure mapping config/deployments/current_test_setup.yaml --foxglove
./scripts/odin-service.sh start
```

Use `localization`, `planning`, or `navigation` with a saved profile. Use
`./scripts/odin-service.sh configure odometry` for the diagnostic.

| Command | Action |
|---|---|
| `./scripts/odin-service.sh status` | Show service state |
| `./scripts/odin-service.sh logs` | Follow logs; `Ctrl+C` only closes the log view |
| `./scripts/odin-service.sh show` | Show selected mode and profile |
| `./scripts/odin-service.sh stop` | Stop the mode |
| `./scripts/odin-service.sh clear` | Clear selection after stopping |

The service continues after SSH, Wi-Fi, or USB disconnects. Its config is
`/etc/odin1-nav/launcher.env`; change it only through `odin-service.sh`. It is
disabled at boot and does not auto-restart. See
[Systemd launcher](docs/bringup/SYSTEMD_LAUNCHER.md).

## Foxglove

Start a mode with `--foxglove`. On the operator computer, run:

```bash
ssh -L 8765:127.0.0.1:8765 <user>@<jetson-ip>
```

Connect Foxglove to `ws://localhost:8765`. Send planning or navigation goals
on `/foxglove/goal_pose`. See [Foxglove](docs/visualization/FOXGLOVE.md).

## Other scripts

| Command | Purpose |
|---|---|
| `./scripts/plan-path.sh X Y [YAW_DEG]` | Request one path while planning runs |
| `./scripts/set-mission-goal.sh PROFILE GOAL [X Y YAW]` | Set `red_home`, `blue_home`, or `objective` |
| `./scripts/set-mission-goal.sh PROFILE --list\|--validate` | Inspect mission goals |
| `./scripts/setup-remote-desktop.sh` | Install the SSH-tunneled XRDP desktop |
| `./scripts/run-referee-sim.sh idle\|running\|low_hp` | Start fake referee topics |
| `./scripts/check-referee-sim.sh` | Check fake referee topics |
| `./scripts/run-mission-sim.sh idle\|running\|low_hp` | Start the decision-only mission test |
| `./scripts/set-game-state.sh PROGRESS TIME` | Change simulated game state |
| `./scripts/set-robot-state.sh COLOR HP HEAT [ID]` | Change simulated robot state |
| `./scripts/check-mission-sim.sh` | Check mission output and no-motion boundary |

Detailed guides: [Odin1](docs/bringup/ODIN1.md),
[RViz](docs/visualization/RVIZ.md),
[Windows App](docs/visualization/WINDOWS_APP.md),
[Planning](docs/navigation/PLANNING.md), and
[Navigation](docs/navigation/NAVIGATION.md).
