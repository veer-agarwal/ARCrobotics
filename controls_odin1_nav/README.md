# Controls Odin1 Nav

ROS 2 mapping, localization, planning, and navigation for an ARM64 NVIDIA
Jetson with a Manifold Tech Odin1.

Run **Jetson** commands from the repository root. Commands marked **operator
computer** run on the laptop that has Foxglove.

First connect from the operator computer, then enter the repository:

```bash
ssh <user>@<jetson-ip>
cd <controls-odin1-nav-repository>
```

If the repository is not installed, complete
[New Jetson setup](docs/bringup/NEW_JETSON.md) first.

## First mapping deployment

Use this procedure to map a new environment and inspect it wirelessly without
RViz. It assumes the Odin uses the mount and robot geometry in
`config/deployments/current_test_setup.yaml`. A different room does not require
new calibration. A different mount or robot does.

### 1. Deploy and test the hardware

**Jetson — new installation:**

```bash
./scripts/setup.sh
./scripts/setup-systemd-launcher.sh
```

**Jetson — normal code update:**

```bash
git pull --ff-only
./scripts/build.sh
```

Connect and power the Odin1. Then run:

```bash
./scripts/preflight.sh --probe-odin
```

Continue only if preflight reports `0 failure(s)` and confirms that the Odin
activated its streams. The probe does not update firmware.

### 2. Create a profile for this map

Choose a unique lowercase name. This example uses `new_environment_01`:

```bash
cp config/deployments/current_test_setup.yaml \
  config/deployments/new_environment_01.yaml
```

Edit the copied file:

```yaml
profile:
  name: new_environment_01

map:
  name: new_environment_01
  binding: null
```

Do not reuse a map name. Do not edit generated files under `runtime/`.

If only the room changes, stop here. If the robot or Odin mount changes,
measure and update these fields before mapping:

| Profile field | Configure |
|---|---|
| `robot.footprint_m`, `footprint_padding_m`, `body_height_m` | Complete robot collision geometry |
| `odin1.body_to_imu` | Measured Odin pose in `turret_link` |
| `odin1.self_return_exclusions_m` | Measured fixed robot/mount returns only |
| `odin1.obstacle_height_m`, `clearing_height_m` | Floor and obstacle classification |
| `nav2.*` | Inflation, sensor ranges, and Collision Monitor margin |
| `mcu.*` | Jetson wire and echo signs for the board's flashed control calibration |

Keep `frames.planar_body: base_footprint`; it is the gimbal/lidar navigation
frame. Do not copy calibration values between physically different mounts.

### 3. Start mapping

Use the managed launcher so mapping continues after SSH or Wi-Fi disconnects:

```bash
./scripts/odin-service.sh stop
./scripts/odin-service.sh configure mapping \
  config/deployments/new_environment_01.yaml --foxglove
./scripts/odin-service.sh start
./scripts/odin-service.sh logs
```

Wait for:

```text
Device ready and streams activated
Using deterministic ground classification in 'turret_link'
```

Press `Ctrl+C` to close the log view. This does not stop mapping.

### 4. Connect Foxglove over Wi-Fi

The Jetson and operator computer must be on the same Wi-Fi network or hotspot.
The Odin stays connected to the Jetson by USB.

**Operator computer:**

```bash
ssh -N -L 8765:127.0.0.1:8765 <user>@<jetson-ip>
```

Keep that terminal open. In Foxglove, open a **Foxglove WebSocket** connection:

```text
ws://127.0.0.1:8765
```

Add a **3D** panel with these settings:

```text
Fixed frame: odom
Display frame: odom
Topics: /mapping/cloud_filtered, /mapping/occupancy, /robot/odometry,
        /tf, /tf_static
```

For the occupancy map, white is observed floor, black is occupied, and gray is
unobserved. Reject the map if clear floor becomes black or a black strip touches
the Odin axes. Color `/mapping/cloud_filtered` by `z` from `-0.05` through
`0.50` meters: floor returns should sit on the grid plane while walls and
obstacles rise above black cells. If Wi-Fi drops, reopen the SSH tunnel and
reconnect Foxglove. Do not restart a healthy mapping service.

### 5. Map the area

Move the robot slowly and keep it level. Pause for at least one second at each
viewpoint. Revisit occluded floor and view walls and thin obstacles from more
than one position.

Mapping does not start Nav2 control or intentionally publish a chassis command.

### 6. Save the map

Keep mapping active. Open another SSH terminal to the Jetson and run:

```bash
./scripts/save-map.sh config/deployments/new_environment_01.yaml
```

Wait for:

```text
Map transfer completed and deployment profile sealed.
```

Then stop mapping:

```bash
./scripts/odin-service.sh stop
```

The saved deployment is:

```text
runtime/maps/new_environment_01/deployment.yaml
```

### 7. Verify the saved map

Keep the Odin near a distinctive part of the mapped route. Start localization:

```bash
./scripts/odin-service.sh configure localization \
  runtime/maps/new_environment_01/deployment.yaml --foxglove
./scripts/odin-service.sh start
./scripts/odin-service.sh logs
```

Wait for `relocalization success!`. Reconnect Foxglove if necessary. Change the
3D panel to:

```text
Display frame: map
Topics: /map, /robot/odometry, /tf, /tf_static
```

Confirm that the robot pose aligns with the room and its complete footprint is
in known free space. An Odin relocalization message by itself does not accept
the paired Nav2 map.

Stop when the check is complete:

```bash
./scripts/odin-service.sh stop
```

## Run a saved map

Replace `<map-name>` with a directory under `runtime/maps/`.

| Task | Managed mode | Result |
|---|---|---|
| Check localization | `localization` | Loads the map; no planner or control |
| Preview paths | `planning` | Publishes `/plan`; cannot publish velocity |
| Run Nav2 control | `navigation` | Can publish `/cmd_vel` |

### Localization check

Localization loads both saved maps but cannot plan or command motion:

```bash
./scripts/odin-service.sh stop
./scripts/odin-service.sh configure localization \
  runtime/maps/<map-name>/deployment.yaml --foxglove
./scripts/odin-service.sh start
./scripts/odin-service.sh logs
```

Wait for `relocalization success!`, verify the pose and map in Foxglove, then
stop the service.

### Path preview without movement

Planning adds Nav2 path generation but deliberately starts no velocity nodes:

```bash
./scripts/odin-service.sh stop
./scripts/odin-service.sh configure planning \
  runtime/maps/<map-name>/deployment.yaml --foxglove
./scripts/odin-service.sh start
```

In Foxglove, publish a goal pose on `/foxglove/goal_pose` with
`header.frame_id: map`. Confirm `/plan` reaches the requested free-space pose.
Planning mode cannot publish velocity or reach the MCU.

### Navigation with real chassis commands

Use this only after the MCU bench test, wheels-up axis test, footprint check,
and emergency-stop check pass. The required command convention is:

```text
+vx = gimbal/lidar forward
+vy = gimbal/lidar left
+wz = counter-clockwise chassis rotation
```

The current profiles keep the existing board firmware unchanged. The Jetson
converts ROS `(vx, vy, wz)` to MCU-wire `(vx, -vy, wz)` and normalizes the
accepted command echo back to ROS signs. Do not change `mcu.*` without a
separate low-command bench test for each axis.

Configure the managed navigation service with explicit chassis output:

```bash
./scripts/odin-service.sh stop
./scripts/odin-service.sh configure navigation \
  runtime/maps/<map-name>/deployment.yaml --foxglove --enable-chassis
./scripts/odin-service.sh start
./scripts/odin-service.sh logs
```

Continue only after the logs show all three lines:

```text
relocalization success!
MCU bridge ready
MCU chassis output armed
```

In Foxglove, confirm `/mcu/bridge_healthy` is true and
`/mcu/cmd_vel_echo` is zero before publishing a goal. A nonzero echo uses ROS
signs after the profile calibration. Publish the goal on
`/foxglove/goal_pose` in the `map` frame. Watch `/plan`, the local costmap,
`/cmd_vel`, and `/mcu/cmd_vel_echo`; keep the emergency stop ready.

Cancel the goal before stopping:

```bash
./scripts/odin-service.sh stop
```

Without `--enable-chassis`, navigation can compute `/cmd_vel` but cannot reach
the MCU. The enabled adapter clamps speed and fails closed on stale commands,
bridge telemetry, or obstacle clouds. See
[Navigation](docs/navigation/NAVIGATION.md) for the limits and safety checks.

## Service commands

| Command | Action |
|---|---|
| `./scripts/odin-service.sh show` | Show the selected mode and profile |
| `./scripts/odin-service.sh status` | Show whether the mode is active |
| `./scripts/odin-service.sh logs` | Follow logs without owning the process |
| `./scripts/odin-service.sh stop` | Stop the active mode cleanly |
| `./scripts/odin-service.sh clear` | Clear the selection after stopping |

The service is disabled at boot and does not restart automatically. Only one
Odin hardware mode can run at a time.

## Direct development commands

Use these instead of systemd for a short foreground test:

| Task | Command |
|---|---|
| Test Odin odometry | `./scripts/run.sh odometry` |
| Map with local RViz | `./scripts/run.sh mapping PROFILE --visualize` |
| Map with Foxglove | `./scripts/run.sh mapping PROFILE --foxglove` |
| View a saved map in local RViz | `./scripts/run.sh view-map runtime/maps/<map-name>/deployment.yaml` |

Press `Ctrl+C` to stop a foreground mode. `--camera` enables a short high-load
RGB mapping diagnostic; do not use it for the mapping-quality run.

## Simulation builds: native and Docker

The simulation has three independent builds of `ros_ws`; building one never
touches the others.

| Build | Directories | Built by | Use it for |
|---|---|---|---|
| Docker (dev container) | `ros_ws/build_docker`, `install_docker`, `log_docker` | `./scripts/run-sim.sh build` | The Odin1 sim on any host with Docker, no local ROS install: `run-sim.sh sim`, `test`, `teleop`, `check` |
| Docker (auto-aim container) | `ros_ws/docker_autoaim/{build,install,log}` | `./scripts/run-autoaim-docker.sh build` | The auto-aim sim on any host with Docker, no local ROS install (ADR 0032). Needs CV_Detection, which is bind-mounted. `run-autoaim-docker.sh control` drives the Sentry and the target from one terminal |
| Native | `ros_ws/build`, `install`, `log` | `./scripts/run-autoaim.sh build`, `./bootstrap.sh desktop --native` | The auto-aim sim (needs CV_Detection, ROS 2 Humble and Gazebo Harmonic on the host), and native sim runs |

CMake caches hold absolute paths, which differ between the host and the
container's `/workspace`, so the three builds cannot share directories. Rebuild each
after source changes; `./bootstrap.sh desktop|jetson` (no `--native`) uses the
prebuilt runtime image and none of them. On WSL2, `run-sim.sh` gives the
container the GPU through `docker/compose.sim.gpu-wsl.yaml`.

## Gazebo camera

With the Gazebo GUI, both simulations start in a chase camera: the view
follows the Sentry from 0.8 m behind and 2.4 m above its base, looking at the
middle of the robot, and turns with it. The follow and look-at gains are 1.0,
so the camera snaps to the robot every frame with no lag or smoothing. The
view is steep on purpose: the line of sight clears 1.5 m within 0.44 m of the
robot, so the field's 1.42 m panels and `test_arena`'s 1.5 m walls never hide
it.

- `C` in the drive window (`run-sim.sh drive`, `run-autoaim.sh drive`)
  toggles between the chase camera and the free camera.
- `chase:=false` starts in the free camera.
- `chase_cam.py --offset X Y Z` sets another offset, in the robot frame.
- The layout is `ros_ws/src/sentry_sim/config/gui.config`; the camera is
  attached by `scripts/chase_cam.py` once the robot has spawned.

## WSL2 rendering: lite mode

On Windows the Gazebo GUI, RViz and the GPU lidar render through WSLg, which
passes OpenGL to the GPU through Mesa's Direct3D 12 translation. Rendering is
the bottleneck there, not the GPU (it sat at 33-46% against an idle level of
about 30%) and not the CPU (16 cores, under 5 in use). `--lite` trims the
rendering:

```bash
./scripts/run-sim.sh sim --lite          # or GAZEBO_LITE=1 ./scripts/run-sim.sh sim
./scripts/run-autoaim.sh run --lite trajectory:=strafe
./scripts/run-autoaim-docker.sh run --lite trajectory:=strafe    # the Docker auto-aim path
```

(`odin1-sim.bat --lite`, `autoaim-sim.bat --lite`, or a Windows environment
variable `GAZEBO_LITE=1`, do the same from Windows.) Lite mode (`lite:=true`
in `sim.launch.py`) turns off shadows (scene and lights, in a generated copy of
the world), sends scene updates to the GUI at 30 Hz instead of 60, leaves out
the GUI's entity tree and component inspector (`config/gui_lite.config`), skips
RViz, and skips the robot camera unless `with_camera:=true`. Physics, the
Odin1 lidar and IMU, and every topic rate are unchanged. Gazebo 8 has no
setting for the 3D view's frame rate itself, so it is not capped; lite makes
each frame cheaper instead.

Measured on the RTX 2070 Super PC (native, GUI on, 30 s, robot standing):

| Run | Real-time factor | GUI FPS | GPU | CPU (cores) | Physics steps / sim s | `/odin1/cloud_raw` |
|---|---|---|---|---|---|---|
| `arc_arena`, default (GUI + RViz) | 0.84 | 40.6 | 33% | 4.5 | 1000 | 15.1 Hz |
| `arc_arena`, lite | 1.00 | 48.9 | 46% | 3.7 | 1000 | 15.2 Hz |
| `test_arena` (shadows), default | 0.61 | 21.5 | 36% | 3.0 | 1000 | 15.1 Hz |
| `test_arena`, lite | 1.00 | 48.0 | 37% | 3.6 | 1000 | 15.2 Hz |

This is a WSLg limitation: the Jetson (headless) and native Linux desktops
render directly and do not need lite mode.

## Windows (WSL)

PC convenience only: on Linux and the Jetson, run `scripts/run-sim.sh` and
`scripts/run-autoaim.sh` directly.

Double-click a launcher in `scripts\windows\` (or copy it to the desktop; it
does not depend on its own location):

| Launcher | Starts in WSL | With no arguments | Drive window |
|---|---|---|---|
| `odin1-sim.bat` | `scripts/run-sim.sh` (Docker) | `sim` | `run-sim.sh drive`, once the container is up and `/clock`, `/robot/odometry` and `/odin1/cloud_raw` publish |
| `autoaim-sim.bat` | `scripts/run-autoaim.sh` (native) | `run trajectory:=strafe gimbal_mode:=tracking` | `run-autoaim.sh drive` once the aim stack is up; `drive-target` for `trajectory:=keyboard`; none for `gimbal_mode:=fixed` (not drivable) |

The drive window takes the WASD keys (W/S forward/back, A/D strafe, Q/E rotate,
Shift boost, Space stop, `+`/`-` speed, C chase/free camera). Closing it ends
only the driver; when the simulation ends or its window is closed, the drive
window closes too.

Arguments pass through from a Command Prompt, for example
`odin1-sim.bat world:=test_arena` or `autoaim-sim.bat sweep latency_s 0 0.05 -- trajectory:=constant`;
launch arguments alone mean `sim` / `run`, and only those open a drive window.
Each launcher uses the first running WSL distribution, else the default one,
else `Ubuntu-22.04`, and pauses when the simulation exits with an error so the
message stays visible. `scripts/windows/with-drive-window.sh` does the waiting
and the second window.

The clone is expected at `~/arc/controls_odin1_nav` inside WSL. Only if it is
elsewhere, set the Windows environment variable `SENTRY_REPO` (or edit its
default at the top of the `.bat`) to the WSL path, for example `~/src/controls_odin1_nav`.
Opened from `\\wsl.localhost\...`, cmd prints "UNC paths are not supported";
that warning is harmless.

## More information

- [Deployment profile fields](docs/integration/DEPLOYMENT_PROFILE.md)
- [Odin1 hardware and map acceptance](docs/bringup/ODIN1.md)
- [Managed launcher](docs/bringup/SYSTEMD_LAUNCHER.md)
- [Foxglove topics and goal tool](docs/visualization/FOXGLOVE.md)
- [Planning](docs/navigation/PLANNING.md)
- [Navigation](docs/navigation/NAVIGATION.md)
- [New Jetson setup](docs/bringup/NEW_JETSON.md)
- [Sentry and Odin1 Gazebo simulation](docs/simulation/ODIN1_SIM.md) — Part 2
  bridge interfaces and `run-sim.sh check-interfaces` validation
- [Bootstrap the simulation on a PC or Jetson](docs/simulation/BOOTSTRAP.md)
- [Auto-aim simulation](ros_ws/src/sentry_autoaim_sim/README.md)
