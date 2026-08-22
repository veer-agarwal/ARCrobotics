# Agent Guide for Jetson Robot Operations

Use this guide when a developer asks an agent to connect to a Jetson or help
with robot configuration, mapping, relocalization, planning, navigation, or
Foxglove.

Run project commands on the **Jetson host** from the repository root. ROS 2
runs in project containers. Do not enter a container before using the project
scripts.

## 1. Get connection details

First inspect existing SSH aliases without exposing private keys or saved
secrets. If no verified alias applies, ask the developer for:

1. The Jetson hostname or IP address.
2. The Jetson Linux username.
3. The authentication method: SSH key or password.
4. The repository path and intended Git branch, if they are not known.
5. The current network path: Wi-Fi, Ethernet, or operator-to-Jetson USB.
6. Which cable will be disconnected during operation.

Ask for a Wi-Fi SSID and password only when Wi-Fi configuration is part of
the task. Prefer SSH keys. If password authentication is necessary, let `ssh`,
`sudo`, or the network tool request it interactively. Do not place a password
in a command, shell history, repository file, log, or final response. Never
store credentials, private keys, access tokens, or Jetson serial numbers in
Git.

If the developer gives a password in chat, use it only for the requested
connection. Do not repeat it. Do not add `sshpass` or weaken SSH settings.

The first SSH connection can show a host-key fingerprint. Ask the developer
to confirm it from a trusted record or the Jetson console before accepting an
unexpected or changed key. Do not delete a known-host entry only to silence a
warning.

## 2. Connect with SSH

From the **operator computer**:

```bash
ssh USER@JETSON_ADDRESS
```

An SSH config alias is optional and must not contain a password:

```sshconfig
Host team-jetson
    HostName JETSON_ADDRESS
    User USER
    IdentityFile ~/.ssh/id_ed25519_jetson
    IdentitiesOnly yes
    ServerAliveInterval 30
    ServerAliveCountMax 3
```

Then connect with `ssh team-jetson`.

After login, verify the target before making a change:

```bash
hostname
id
cd REPOSITORY_PATH
git status --short --branch
git log -1 --oneline
```

Preserve unknown worktree changes. Follow the Git permission rules in
`AGENTS.md` before checkout, pull, commit, push, or history changes.

## 3. Distinguish the two USB connections

These connections have different requirements:

| Connection | Can disconnect during a managed mode? |
|---|---|
| Operator computer to Jetson | Yes, after the systemd service is active |
| Odin1 sensor to Jetson | No |

The Odin1 USB and power connections must stay attached during mapping,
relocalization, planning, and navigation. If the developer says they will
“unplug USB,” ask which connection they mean before starting.

The systemd service makes a mode independent of SSH, Wi-Fi, Ethernet, or the
operator-computer USB link. It does not make the mode survive an Odin1
disconnect or a Jetson reboot. The service is disabled at boot and does not
restart itself after a fault.

## 4. Configure a robot

Use one unbound YAML deployment profile in `config/deployments/` as the human
configuration source. Do not edit generated files under `runtime/`.

Before making or changing a profile, ask for the applicable measured values:

- robot footprint, padding, and height;
- rigid robot frame and Odin1 IMU mount translation and rotation;
- Odin minimum range and robot or sensor exclusion volumes;
- obstacle and clearing height limits;
- mapping resolution, range, and rate requirements;
- Nav2 inflation, obstacle range, and collision margin;
- the flashed MCU wire signs, echo signs, and angular command scale; and
- a unique profile name and map name.

Do not copy the current test mount values to another robot. A changed robot
geometry, Odin mount, frame, filtering volume, or mapping configuration needs
a new unbound profile and a new map. Nav2 tuning and mission-goal edits can be
made on a sealed profile without changing map artifact hashes.

For a new configuration:

```bash
cp config/deployments/current_test_setup.yaml \
  config/deployments/ROBOT_NAME.yaml
```

Set unique `profile.name` and `map.name` values. Keep `map.binding: null`.
Review the complete diff with the developer before using a new physical
configuration. Read
[DEPLOYMENT_PROFILE.md](../integration/DEPLOYMENT_PROFILE.md) for the schema.

## 5. Prepare the Jetson

Run these checks:

```bash
./scripts/preflight.sh
./scripts/preflight.sh --probe-odin
```

The active probe briefly opens the Odin1 but does not change its firmware.
Do not probe while another Odin mode is active.

On a Jetson model other than the verified Orin Nano, an unverified-platform
warning is expected. Continue only if the later Docker, NVIDIA, GPU, USB, and
ROS checks pass. Do not report the platform as supported until its mapping,
save, relocalization, planning, Foxglove, and managed shutdown tests pass.

Install the connection-independent launcher once, with developer permission
for the host change:

```bash
./scripts/setup-systemd-launcher.sh
```

The installer leaves the service stopped, unconfigured, and disabled at boot.

Before switching a managed mode, inspect the current selection and state:

```bash
./scripts/odin-service.sh show
./scripts/odin-service.sh status
```

If a mode is active, report it. Stop it only when the developer's request
authorizes the interruption.

## 6. Map while the operator link disconnects

Mapping must use an unbound profile with a new, unused `map.name`. Keep the
Odin1 connected to the Jetson for the entire session.

On the **Jetson host**:

```bash
./scripts/odin-service.sh configure mapping \
  config/deployments/ROBOT_NAME.yaml --foxglove
./scripts/odin-service.sh start
./scripts/odin-service.sh status
```

Do not treat a successful `start` command as a successful sensor test. Inspect
the journal:

```bash
./scripts/odin-service.sh logs
```

Wait for the Odin ready messages and live mapping output. Press `Ctrl+C` to
leave the log view; this does not stop mapping. Verify the live occupancy map
in Foxglove before the robot moves.

Before physical robot movement, apply the movement checks in `AGENTS.md`:
explicit developer request, ready emergency stop, safe area, and low speed.

After the service is active, the operator-computer cable or network can be
disconnected. Mapping continues on the Jetson. Foxglove disconnects when its
SSH tunnel closes, but mapping does not. Reconnect by any reachable Jetson
network path and check:

```bash
./scripts/odin-service.sh status
./scripts/odin-service.sh logs
```

Keep mapping active. Save from a second Jetson shell:

```bash
./scripts/save-map.sh config/deployments/ROBOT_NAME.yaml
```

Wait for:

```text
Map transfer completed and deployment profile sealed.
```

Then stop the service:

```bash
./scripts/odin-service.sh stop
```

The saved profile is `runtime/maps/MAP_NAME/deployment.yaml`. Do not report
the map as complete until the save message is observed. Do not commit map
artifacts.

## 7. Relocalize

Use the sealed profile made by `save-map.sh`. Do not use the unbound source
profile. Stop an active prior mode before reconfiguration, with the developer's
authorization.

```bash
./scripts/odin-service.sh configure localization \
  runtime/maps/MAP_NAME/deployment.yaml --foxglove
./scripts/odin-service.sh start
./scripts/odin-service.sh logs
```

Wait for `relocalization success!`. Then confirm that the robot pose and live
Odin data align with the saved map. A process start without that message is
not a successful relocalization test.

Stop when the check is complete:

```bash
./scripts/odin-service.sh stop
```

## 8. Preview paths

Use planning mode for the normal no-motion path test:

```bash
./scripts/odin-service.sh configure planning \
  runtime/maps/MAP_NAME/deployment.yaml --foxglove
./scripts/odin-service.sh start
./scripts/odin-service.sh logs
```

Wait for both `relocalization success!` and
`Nav2 path preview is active.`

Request one path from another **Jetson host** shell:

```bash
./scripts/plan-path.sh 1.5 -0.5 90
```

The arguments are map-frame X metres, Y metres, and optional yaw degrees.
Planning republishes previews on `/plan` and cannot publish velocity.

Use navigation mode only after the developer explicitly requests it and the
movement checks pass:

```bash
./scripts/odin-service.sh configure navigation \
  runtime/maps/MAP_NAME/deployment.yaml --foxglove
```

Navigation can publish `/cmd_vel`, but it does not reach the MCU unless the
operator also supplies `--enable-chassis`. Use that flag only after the MCU
bench test, emergency-stop check, clear-area check, and low-speed review.
Foxglove goal input does not bypass that safety boundary.

The current profiles compensate for the already-flashed board on the Jetson.
They do not require an MCU firmware update. Before using a different board,
verify each `mcu.*` sign one axis at a time with the wheels lifted.

## 9. Connect Foxglove

Start the Jetson mode with `--foxglove`. On the **operator computer**, keep
this tunnel open:

```bash
ssh -N -L 8765:127.0.0.1:8765 USER@JETSON_ADDRESS
```

In Foxglove, open a Foxglove WebSocket connection to:

```text
ws://127.0.0.1:8765
```

Use `/mapping/occupancy` while mapping. For saved-map planning, display
`/map`, `/robot/odometry`, `/odin1/cloud_obstacles`,
`/global_costmap/costmap`, `/plan`, `/tf`, and `/tf_static`.

For planning or navigation goals, configure the 3D panel pose tool as:

```text
Topic:  /foxglove/goal_pose
Schema: geometry_msgs/msg/PoseStamped
Frame:  map
```

The bridge listens only on Jetson localhost and has no separate login. Never
expose port 8765 directly on Wi-Fi. If the operator connection drops, reopen
the SSH tunnel and reconnect Foxglove; do not restart a healthy managed mode.

Read [FOXGLOVE.md](../visualization/FOXGLOVE.md) for the topic allowlist and
layout procedure.

## 10. Report results

State what was observed, not only which command ran. For hardware work,
report:

- Jetson hostname and selected repository branch, without credentials;
- profile and mode;
- service state;
- Odin ready, map-save, or relocalization success message as applicable;
- whether Foxglove connected;
- whether planning or navigation was used; and
- tests that remain unverified.

Do not claim that mapping, relocalization, or planning passed if the hardware
output was not observed. Do not repeat passwords or tokens in the report.
