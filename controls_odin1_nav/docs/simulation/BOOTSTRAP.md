# Bootstrap the simulation

One command takes a fresh clone to a running simulation that has passed its
acceptance test:

```bash
git clone --branch odin1-gazebo-sim https://gitlab.com/nyu-robomaster/autonomy/controls_odin1_nav.git
cd controls_odin1_nav
./bootstrap.sh jetson     # Jetson Orin Nano / AGX Orin: headless, no GUI
./bootstrap.sh desktop    # PC: Gazebo GUI and RViz
```

> **Status.** Verified on a WSL2 PC (x86_64) with the native headless path
> (`./bootstrap.sh jetson --native`): smoke test 16/16, real-time factor 1.0. The Docker image, the arm64 build, GPU access in
> containers and every Jetson step are **designed, not verified**. The Jetson
> versions in `config/targets.env` are still `UNKNOWN`. Report results from the
> Nano and the AGX before relying on this path.

## What bootstrap.sh does

1. Reads `config/targets.env` and detects the machine: x86 PC, WSL2, or a
   Jetson (L4T release from `/etc/nv_tegra_release`, JetPack from the
   `nvidia-jetpack` package). On a Jetson it warns, without failing, when the
   detected release disagrees with `targets.env`.
2. Finds how containers reach the GPU: the `nvidia` Docker runtime, CDI
   devices, or WSL2 `/dev/dxg`. It adds the matching
   `docker/compose.sim.gpu-*.yaml` file.
3. Pulls `SIM_IMAGE@SIM_IMAGE_DIGEST`. While no digest is pinned, it builds the
   image locally instead (slow on a Jetson, see [Registry](#registry)).
4. Starts the `sim-jetson` or `sim-desktop` service from `compose.sim.yaml`,
   with host networking, as your user, on ROS domain 42.
5. Runs `scripts/smoke_test.sh` and prints PASS/FAIL for each check.

Options: `--build` (build instead of pull), `--no-smoke`, `--down` (stop),
`--native` (no Docker; uses ROS 2 Humble and Gazebo Harmonic installed on the
host). Extra launch arguments go in `SIM_LAUNCH_ARGS`, for example
`SIM_LAUNCH_ARGS="physics_step:=0.002" ./bootstrap.sh jetson`.

`./scripts/run-sim.sh` is unchanged and still the development workflow: it
bind-mounts the repository and builds the workspace in the container.

## Versions: config/targets.env

All JetPack, L4T, base-image, image-digest and arena values live in
`config/targets.env`. Nothing else hardcodes them. To record the Jetson
versions once you have them:

```bash
cat /etc/nv_tegra_release                         # on each Jetson
apt show nvidia-jetpack 2>/dev/null | grep Version
./scripts/set_targets.sh AGX_JETPACK=<x.y> AGX_L4T=<a.b.c> NANO_JETPACK=<x.y> NANO_L4T=<a.b.c>
```

`set_targets.sh` accepts only existing keys and prints every change. The
arena is `ARENA_VARIANT`, the name of a world in `ros_ws/src/sentry_sim/worlds`.

Decisions that depend on the JetPack release are numbered branches in
`scripts/lib/targets.sh`:

| | Decision | Where it changes behaviour |
|---|---|---|
| D1 | Host OS: Ubuntu 22.04 (L4T 36) or 24.04 (L4T 38+), where Humble runs only in the container | message from `bootstrap.sh` |
| D2 | GPU access: `nvidia` runtime, CDI, WSL2, or none | `docker/compose.sim.gpu-*.yaml` |
| D3 | L4T base image, only if the generic image cannot render the GPU lidar | `L4T_BASE_IMAGE`, `targets_l4t_base_image` |
| D4 | Whether both Jetsons share one image: yes with the generic base; no if D3 is needed and their L4T releases differ | follows from D3 |
| D5 | ros_gz on arm64: built from source (no OSRF arm64 binary) | `docker/Dockerfile.sim` |

## Registry

The image is published once and pulled by digest, so a Jetson never compiles
anything. Pulling is what makes the Orin Nano target (clone to passing smoke
test in under 10 minutes) realistic; a local arm64 build compiles ros_gz and
takes much longer.

Publish from the PC (needs a GitLab personal access token with
`write_registry`):

```bash
docker login registry.gitlab.com
./scripts/build_image.sh --push            # amd64 + arm64 (arm64 under QEMU: slow)
```

Faster: build each architecture natively and combine them:

```bash
./scripts/build_image.sh --push --platforms linux/arm64   # on a Jetson
./scripts/build_image.sh --push --platforms linux/amd64   # on the PC
./scripts/build_image.sh --combine                        # either machine, same commit
```

`--push` and `--combine` write the digest into `config/targets.env`. Commit
that change so every clone pulls the same image.

Log in on each Jetson with a read-only deploy token (GitLab: Settings,
Repository, Deploy tokens, scope `read_registry`; needs Maintainer):

```bash
docker login registry.gitlab.com -u <deploy-token-username>
```

## Install Docker

Jetson: follow [New Jetson setup](../bringup/NEW_JETSON.md) for Docker and the
NVIDIA Container Toolkit. Check with
`docker info | grep -i runtimes` (expect `nvidia`) or `nvidia-ctk cdi list`.

WSL2 PC: install Docker Engine inside WSL (not Docker Desktop) and the NVIDIA
Container Toolkit, following their official Ubuntu instructions. Containers
render through `/dev/dxg` and Mesa's d3d12 driver
(`docker/compose.sim.gpu-wsl.yaml`). If the GUI does not render in the
container, use `./bootstrap.sh desktop --native`.

## Smoke test

```bash
./scripts/smoke_test.sh               # finds the sim container, else checks this host
SMOKE_MIN_RTF=0.6 ./scripts/smoke_test.sh
```

It checks that `/clock` runs; that `/odin1/cloud_raw` (15 Hz), `/odin1/imu`
(200 Hz), `/robot/odometry` (50 Hz) and `/joint_states` (100 Hz) publish within 15%,
measured in simulation time; that the TF edges from `odom` to `lidar`, `imu`
and `pitch_link` exist with one parent each; that the real-time factor is at
least `SMOKE_MIN_RTF` (default 0.8); and that every node has
`use_sim_time=true`. It is the acceptance test for every later phase.

If the real-time factor is low on the Orin Nano:

1. Set the maximum power mode: `sudo nvpmodel -m 0 && sudo jetson_clocks`.
2. Double the physics step:
   `SIM_LAUNCH_ARGS="physics_step:=0.002" ./bootstrap.sh jetson`.

If `/odin1/cloud_raw` is missing, the container has no GPU rendering. Check the
`GPU access` line that `bootstrap.sh` prints.

## Auto-aim simulation

The auto-aim simulation (`ros_ws/src/sentry_autoaim_sim`) is a separate stack: it
runs CV_Detection's real tracker, processor and solver against a simulated
target. It has its own launcher, and a Docker path of its own (ADR 0032), because
it also builds two packages from a CV_Detection checkout.

> **Status.** The native path is the verified one. The Docker path is complete
> but **not yet run end to end**: the image build, the `yolo_cpp` build in the
> container and the windows on the host display are unverified. Report the
> result of the first run on each kind of machine.

```bash
git clone --branch gazebo-sim-CV <CV_Detection> ../CV_Detection   # next to this repository
./scripts/run-autoaim-docker.sh build
./scripts/run-autoaim-docker.sh run gimbal_mode:=tracking
./scripts/run-autoaim-docker.sh run headless:=true duration_s:=20   # one scored run, then exit
./scripts/run-autoaim-docker.sh drive        # second terminal, while a tracking run is up
./scripts/run-autoaim-docker.sh down
```

The wrapper detects GPU access the same way as `bootstrap.sh` and adds the same
`docker/compose.sim.gpu-*.yaml` file, so a machine with no GPU access also runs
(Gazebo renders in software, with a lower real-time factor). It opens the Gazebo
and RViz windows on the host display, except with `headless:=true`.

It runs `scripts/run-autoaim.sh` inside the container, unchanged, so the Docker
and native paths take the same commands and arguments. The native path needs ROS
2 Humble, Gazebo Harmonic and `ros_gz` on the host; use it on Ubuntu 22.04 with
`./scripts/run-autoaim.sh`. Set `CV_DETECTION_DIR` when CV_Detection is not next
to this repository. Results stay on the host in `~/sentry_autoaim_runs`
(`summary.csv` and one `run_*.csv` per run). The container workspace builds into
`ros_ws/docker_autoaim`, so it never touches the native build or `run-sim.sh`'s.

The arguments, the scores and the limits of the model are in
[sentry_autoaim_sim/README.md](../../ros_ws/src/sentry_autoaim_sim/README.md).

## Split-host runs (simulation and nodes on different machines)

Every machine must use ROS domain 42 and must not set `ROS_LOCALHOST_ONLY=1`.
The robot's vision stack uses domain 37 with `ROS_LOCALHOST_ONLY=1`, so
simulated topics never reach a live robot stack. Start vision nodes for a sim
run with `ROS_DOMAIN_ID=42` explicitly.

Discovery uses unicast peers, because multicast does not cross the WSL2 NAT
reliably. On each machine, list the other machines' addresses:

```bash
SIM_DDS_PEERS="192.168.1.31" ./bootstrap.sh desktop        # simulation side
eval "$(./scripts/dds_peers.sh --export 192.168.1.20)"     # node side, then ros2 daemon stop
```

### WSL2 networking

The default WSL2 NAT hides the Linux VM from the LAN. Use mirrored networking.
In `%UserProfile%\.wslconfig` on Windows:

```ini
[wsl2]
networkingMode=mirrored
```

Then run `wsl --shutdown` in PowerShell and reopen WSL. Allow DDS through
the Hyper-V firewall (PowerShell as administrator; domain 42 uses UDP ports
17900 to 18149):

```powershell
New-NetFirewallHyperVRule -Name ROS2-DDS-42 -DisplayName "ROS 2 DDS domain 42" `
  -Direction Inbound -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' `
  -Protocol UDP -LocalPorts 17900-18149
```
