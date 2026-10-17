# Set Up a New Jetson

Use this verified procedure on a Jetson Orin Nano Developer Kit. Run project
commands on the Jetson host. Run them from the repository root.

Last review: 2026-08-17.

## 1. Install Jetson Linux

Install a supported NVIDIA Jetson Linux release. Complete the first-boot user,
network, locale, and time setup. Use the NVIDIA
[Jetson Orin Nano quick-start guide][jetson-quick-start].

This project works with this host:

- ARM64 Jetson Orin Nano Developer Kit
- Ubuntu 24.04
- Jetson Linux R39.2

`preflight.sh` also recognizes other ARM64 NVIDIA Jetsons, including AGX
Xavier, Xavier NX, AGX Orin, and Orin NX. It reports an unverified-platform
warning and continues all checks. Use the NVIDIA installation procedure for
that exact model and Jetson Linux release. Do not treat a preflight pass as
platform acceptance until the Odin probe, mapping, save, relocalization,
planning, Foxglove, and managed shutdown tests pass on that model.

ROS 2 Humble runs in the Ubuntu 22.04 ROS container. It does not run on the
host. Test the project again after a Jetson Linux update.

**Host:** Install the tools that you need to clone the project:

```bash
sudo apt update
sudo apt install -y ca-certificates curl git
```

## 2. Install Docker and NVIDIA support

Use the current NVIDIA [Jetson Docker guide][jetson-docker]. Its current
procedure uses these host commands:

```bash
sudo apt update
sudo apt install -y nvidia-container curl
curl https://get.docker.com | sh
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl daemon-reload
sudo systemctl restart docker
sudo usermod -aG docker "$USER"
```

Log out. Then log in again. This action updates your Docker group membership.
The Docker group gives root-level host access. Add only trusted users.

Verify the installation:

```bash
docker version
docker compose version
nvidia-ctk --version
```

If you cannot use the Docker install script, use the Docker
[Ubuntu Engine guide][docker-ubuntu]. Install the
[Compose plugin][docker-compose]. Use `docker compose`, not `docker-compose`.

## 3. Clone the project

Set up GitLab SSH access. Then run:

```bash
mkdir -p ~/Documents
cd ~/Documents
git clone git@gitlab.com:nyu-robomaster/autonomy/controls_odin1_nav.git \
  Controls_Odin1_Nav
cd Controls_Odin1_Nav
```

Record the branch and commit:

```bash
git status --short --branch
git log -1 --oneline
```

Deploy only a branch or commit that the team has tested.

## 4. Set up the project

**Host:** Run:

```bash
./scripts/setup.sh
```

The script does these tasks:

1. Install the `2207:0019` Odin1 USB rule.
2. Build `robomaster-nav:humble-dev` for your user ID.
3. Import the pinned Odin1 driver.
4. Apply the driver configuration patch.
5. Build the ROS packages with one build worker.

The first build downloads all image dependencies. It takes more time than a
cached build.

Install the optional persistent launcher when a headless mode must continue
after the operator disconnects:

```bash
./scripts/setup-systemd-launcher.sh
```

The installer leaves the service inactive and disabled at boot. Read the
[systemd launcher guide](SYSTEMD_LAUNCHER.md) before you configure a mode.

## 5. Connect and check the Odin1

Install the calibrated 0.3048 m square
[test mount](ODIN1.md#test-mount-and-frames). Put the Odin at the front center.
Point its optical face forward. Keep the first 0.20 m of its front field of
view free of robot parts. Do not change its case roll or height. During the
first mapping check, reject the map if a black strip touches the lidar axes in
a clear scene. The measured self-return boxes can differ after an Odin module
or mount change.

Use stable Odin1 power. Use a good USB 3 cable and port. If the Odin1 was
connected during setup, disconnect it and connect it again.

Run the passive check:

```bash
./scripts/preflight.sh
```

Correct each `FAIL`. Firmware archives are not necessary for normal mapping.
Preflight gives a `WARN` if an archive is not present.

If no driver or updater is active, run the short hardware probe:

```bash
./scripts/preflight.sh --probe-odin
```

The probe has a 25-second limit. It checks the driver connection and streams.
It does not update firmware.

Before you save the first map, complete the
[OctoMap floor check](../agents/OCTOMAP_FLOOR_HANDOFF.md). Clear floor in front
must be white, and a real barrier must stay black.

## 6. Start a mode

The current test profile contains the measured square-rig geometry and Odin
mount. Do not use it with a different robot or mount. See the
[deployment profile guide](../integration/DEPLOYMENT_PROFILE.md) before you
make another profile.

Start headless mapping:

```bash
./scripts/run.sh mapping config/deployments/current_test_setup.yaml
```

Start mapping and local RViz from a Jetson desktop terminal:

```bash
./scripts/run.sh mapping config/deployments/current_test_setup.yaml --visualize
```

Start the odometry diagnostic:

```bash
./scripts/run.sh odometry
```

Keep the Odin1 stationary until the driver reports
`Device ready and streams activated`. Press `Ctrl+C` to stop the session.

To save a map, keep mapping open. In a second host terminal, run:

```bash
./scripts/save-map.sh config/deployments/current_test_setup.yaml
```

Wait for `Map transfer completed and deployment profile sealed.` Then stop
mapping with `Ctrl+C`. Stopping mapping before this command completes does not
save the map. The command writes the sealed profile to
`runtime/maps/room_nav_test_02/deployment.yaml`.

Inspect the PCD and occupancy map without the Odin1:

```bash
./scripts/run.sh view-map runtime/maps/room_nav_test_02/deployment.yaml
```

Do not continue until observed floor is white and vertical barriers are black.
A cell hidden by the robot can stay gray until another observation crosses it.
Clear floor must not become black as the robot approaches it. See the
[RViz mapping check](../visualization/RVIZ.md#first-mapping-check).

Restart the Odin1 near its original path and orientation. Then test saved-map
localization:

```bash
./scripts/run.sh localization runtime/maps/room_nav_test_02/deployment.yaml \
  --visualize
```

Wait for `relocalization success!`. The pinned driver then publishes the
`odom -> map` TF edge. TF also provides the inverse lookup. See the official
[mapping and localization flow][odin-map-flow] for Odin mode `2` behavior.

To test dynamic path planning without motion, start planner-only mode:

```bash
./scripts/run.sh planning runtime/maps/room_nav_test_02/deployment.yaml \
  --visualize
```

After relocalization, wait for `Nav2 path preview is active.` Select **Nav2
Goal** in RViz and click a free costmap cell. The path updates at 1 Hz until
you cancel it. You can also request one path from a second host terminal:

```bash
./scripts/plan-path.sh 1.5 -0.5 90
```

Read the [planning guide](../navigation/PLANNING.md) before you evaluate a
path. This mode does not publish velocity commands.

To test referee-driven mission decisions without the robot, run:

```bash
./scripts/run-mission-sim.sh running
```

In another host terminal, run:

```bash
./scripts/set-game-state.sh 4 180
./scripts/set-robot-state.sh red 200 100
./scripts/check-mission-sim.sh
```

The low-health red state selects the symbolic `red_home` role. Use `blue` to
select `blue_home`. The reference MCU meaning is `team_color=false` for red
and `team_color=true` for blue. This test does not start Nav2 or publish a
motion command. See the
[MCU and Jetson bridge guide](../integration/MCU_JETSON_BRIDGE.md).

To run the standard Nav2 replanning and control loop:

```bash
./scripts/run.sh navigation runtime/maps/room_nav_test_02/deployment.yaml \
  --visualize
```

After relocalization, select **Nav2 Goal** in RViz. Navigation mode can publish
`/cmd_vel`. The repository does not forward that topic to a chassis. Read the
[navigation guide](../navigation/NAVIGATION.md) before you add an adapter.

## Deploy a code change

Stop the Odin1 session. Keep maps and firmware in ignored `runtime/`.

Check your worktree before you pull:

```bash
cd ~/Documents/Controls_Odin1_Nav
git status --short
git pull --ff-only
```

Do not pull over local changes that you do not understand.

Use this table to select the next command:

| Changed file | Required action |
| --- | --- |
| Markdown only | No build |
| `scripts/` only | Run `bash -n scripts/*.sh`, then preflight |
| `config/systemd/` | Run `systemd-analyze verify` on the rendered unit |
| ROS source, launch, YAML, RViz, CMake, or `package.xml` | Run `./scripts/build.sh` |
| `compose.yaml` only | Run preflight |
| `docker/Dockerfile` or image packages | Run `./scripts/setup.sh` |
| USB udev rule | Run setup, then reconnect the Odin1 |
| Driver pin or driver patch | Use the migration instructions for that change |
| Odin1 firmware | Use the firmware guide and Manifold support |

For a normal ROS change, run:

```bash
./scripts/build.sh
./scripts/preflight.sh
./scripts/preflight.sh --probe-odin
```

Then test the changed mode with a valid profile. Mapping needs an unbound
profile with a new `profile.name` and `map.name`. Saved modes need the sealed
profile from the applicable map directory. Do not bypass a profile or artifact
validation error.

For an image change, replace `build.sh` with `setup.sh`.

The active probe is optional after a documentation-only change. Use it after a
driver, image, runtime, or hardware change.

## Persistent files

- The repository is a bind mount in each temporary container.
- `ros_ws/build`, `ros_ws/install`, and `ros_ws/log` stay on the host.
- Imported driver source stays on the host and stays outside the top-level Git
  repository.
- Maps and firmware in `runtime/` stay on the host and stay outside Git.
- `docker compose run --rm` removes the temporary container only.

[jetson-quick-start]: https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/quick_start.html
[jetson-docker]: https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/setup_docker.html
[docker-ubuntu]: https://docs.docker.com/engine/install/ubuntu/
[docker-compose]: https://docs.docker.com/compose/install/linux/
[odin-map-flow]: https://manifoldtechltd.github.io/wiki/odin_series/odin1/6.%20map%20and%20relocalizaiton%20api.html
