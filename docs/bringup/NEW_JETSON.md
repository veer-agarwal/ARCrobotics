# New Jetson Bring-up and Redeployment

This is the complete sequence for reproducing the project on another NVIDIA
Jetson Orin Nano Developer Kit and for redeploying later code changes. Project
commands run on the Jetson host from the repository root; do not manually enter
the ROS container first.

## 1. Provision the Jetson host

Install a supported NVIDIA Jetson Linux / JetPack release and complete the
first-boot user, network, locale, and time configuration. Follow NVIDIA's
[Jetson Orin Nano quick-start guide][jetson-quick-start] for a newly flashed
device.

This project was verified on a Jetson Orin Nano Developer Kit with ARM64,
Ubuntu 24.04, and Jetson Linux R39.2. ROS 2 Humble runs inside the project's
Ubuntu 22.04 container, not on the host. A future Jetson Linux change should
be revalidated with preflight and a hardware smoke test before being treated
as supported.

Install the small host tools needed before cloning:

```bash
sudo apt update
sudo apt install -y ca-certificates curl git
```

## 2. Install Docker and the NVIDIA runtime

Use NVIDIA's current [Jetson Docker setup guide][jetson-docker]. Its current
Jetson flow is:

```bash
sudo apt update
sudo apt install -y nvidia-container curl
curl https://get.docker.com | sh
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl daemon-reload
sudo systemctl restart docker
sudo usermod -aG docker "$USER"
```

Log out and back in after changing Docker group membership. Avoid using
`newgrp` as a permanent substitute for a fresh login shell. Membership in the
Docker group effectively grants root-level control of the host; add only
trusted developer accounts.

Verify the host tools:

```bash
docker version
docker compose version
nvidia-ctk --version
```

If Docker's install script is inappropriate for the deployment environment,
use Docker's official [Ubuntu Engine instructions][docker-ubuntu] and install
the [Compose plugin][docker-compose] instead. The repository requires Compose
V2 syntax: `docker compose`, not the old `docker-compose` command.

## 3. Clone the repository

Configure GitLab SSH access for the developer account, then run:

```bash
mkdir -p ~/Documents
cd ~/Documents
git clone git@gitlab.com:nyu-robomaster/autonomy/controls_odin1_nav.git \
  Controls_Odin1_Nav
cd Controls_Odin1_Nav
```

Confirm that the intended deployment branch or commit is checked out:

```bash
git status --short --branch
git log -1 --oneline
```

Do not deploy an arbitrary moving branch to competition hardware without first
recording the tested commit.

## 4. Initialize the project

Run the single setup entry point:

```bash
./scripts/setup.sh
```

It performs, in order:

1. installs the scoped `2207:0019` Odin USB udev rule;
2. builds `robomaster-nav:humble-dev` for the host user's UID and GID;
3. imports the commit-pinned Odin driver;
4. applies the downstream config-file compatibility patch; and
5. builds both ROS packages serially for the 8 GB Jetson.

The first build downloads the ROS base image and Ubuntu/ROS dependencies and
will take substantially longer than later cached builds.

## 5. Connect and check the Odin

Power the Odin from a stable supply and connect it to a USB 3 port with a
known-good cable. If it was connected while `setup.sh` installed the udev rule,
unplug and reconnect it.

Run the passive checklist:

```bash
./scripts/preflight.sh
```

Required checks must show zero failures. Firmware recovery archives are
optional for ordinary mapping, so missing archives are warnings rather than
failures.

When no Odin driver or updater is already running, perform one explicit live
handshake:

```bash
./scripts/preflight.sh --probe-odin
```

This opens the normal odometry driver for at most 25 seconds, verifies that
streams activate, reports only nonsensitive version lines, then stops and
removes the temporary container. It never upgrades firmware.

## 6. Run the desired function

Headless mapping, suitable over SSH:

```bash
./scripts/run.sh mapping
```

Mapping with local RViz, launched from a Jetson desktop terminal:

```bash
./scripts/run.sh mapping --visualize
```

Minimal hardware/odometry diagnostic:

```bash
./scripts/run.sh odometry
```

Keep the Odin stationary until `Device ready and streams activated` appears.
Use `Ctrl+C` to stop the complete session and release USB.

Saved-map relocalization is not yet a supported run mode. When implemented, it
will load a frozen Odin `.bin` map and verify `map -> odom`; it will not modify
that saved map through continued SLAM.

## Code-change and redeployment workflow

Stop the running Odin session before updating. Preserve maps and firmware under
ignored `runtime/`; do not add them to Git.

Start every update with:

```bash
cd ~/Documents/Controls_Odin1_Nav
git status --short
git pull --ff-only
```

If `git status` reports developer changes, review and commit or deliberately
stash them before pulling. Do not overwrite them.

Then use the smallest rebuild appropriate to the change:

| What changed | Required action |
| --- | --- |
| Markdown documentation only | No container or ROS rebuild |
| Host scripts under `scripts/` only | No build; run `bash -n scripts/*.sh` and then preflight |
| Project launch files, YAML/RViz config, `package.xml`, CMake, or ROS source | Run `./scripts/build.sh` |
| `compose.yaml` only | No image rebuild; run preflight to validate Compose |
| `docker/Dockerfile` or image packages | Run `./scripts/setup.sh` to rebuild the image and workspace |
| Odin USB udev rule | Run `./scripts/setup.sh`, then reconnect the Odin |
| Pinned vendor revision or downstream vendor patch | Follow the change's dedicated migration instructions; do not assume an existing patched checkout can be replaced safely |
| Odin firmware | This is a separate hardware maintenance operation; follow the firmware guide and Manifold support, never the normal code deployment path |

For the common ROS-only change, the complete redeploy is:

```bash
git pull --ff-only
./scripts/build.sh
./scripts/preflight.sh
./scripts/preflight.sh --probe-odin
./scripts/run.sh mapping --visualize
```

For a container dependency change, the complete redeploy is:

```bash
git pull --ff-only
./scripts/setup.sh
# Reconnect the Odin if setup refreshed its active device permissions.
./scripts/preflight.sh
./scripts/preflight.sh --probe-odin
./scripts/run.sh mapping --visualize
```

The active probe is recommended after hardware-facing, driver, image, or
runtime changes. It is optional after documentation-only changes.

`build.sh` removes only the generated build and install directories for the
project-owned `ultraviolet_odin1_nav` package before rebuilding it. This
prevents deleted launch/config files from surviving as stale symlinks. It does
not remove vendor source, maps, firmware, or the vendor driver's build output.

## What persists across rebuilds

- The repository is bind-mounted into the disposable container.
- `ros_ws/build`, `ros_ws/install`, and `ros_ws/log` persist on the host but
  remain ignored by Git.
- Imported vendor source is reproduced from `ros_ws/dependencies.repos` and
  remains ignored by the top-level repository.
- Maps and firmware under `runtime/` persist on the host and remain ignored.
- `docker compose run --rm` removes the temporary container, not the image,
  source tree, maps, or firmware archives.

[jetson-quick-start]: https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/quick_start.html
[jetson-docker]: https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/setup_docker.html
[docker-ubuntu]: https://docs.docker.com/engine/install/ubuntu/
[docker-compose]: https://docs.docker.com/compose/install/linux/
