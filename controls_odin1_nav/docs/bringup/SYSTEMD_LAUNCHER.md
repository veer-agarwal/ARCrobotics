# Run an Odin1 Mode with systemd

The systemd launcher keeps one headless Odin1 mode active after an SSH, USB,
or Wi-Fi connection closes. It calls `scripts/run.sh`, so deployment-profile
validation, the shared hardware lock, Docker arguments, and cleanup stay in
one implementation.

The service does not start at boot, restart after a failure, or select a mode
automatically. An operator must configure and start it. Do not enable automatic
navigation startup.

## Install once

**Host:** Run this command as the Jetson account that owns the repository:

```bash
./scripts/setup-systemd-launcher.sh
```

Do not run the installer with `sudo`. It requests administrator access for the
files under `/etc`. The installed service runs as the account that ran the
installer. It receives the `docker` supplementary group only inside the
service.

The initial configuration uses `disabled` mode. The installer does not start
or enable `odin1-nav.service`.

## Configure a mode

Stop the service before you change its mode. Configure mapping with optional
Foxglove access:

```bash
./scripts/odin-service.sh configure mapping \
  config/deployments/current_test_setup.yaml --foxglove
```

Configure a saved-map mode with its sealed profile:

```bash
./scripts/odin-service.sh configure localization \
  runtime/maps/room_nav_test_02/deployment.yaml --foxglove

./scripts/odin-service.sh configure planning \
  runtime/maps/room_nav_test_02/deployment.yaml --foxglove

./scripts/odin-service.sh configure navigation \
  runtime/maps/room_nav_test_02/deployment.yaml --foxglove
```

Navigation can publish `/cmd_vel`, but chassis output is disabled by default.
After the MCU bench test and movement checks pass, configure explicit output:

```bash
./scripts/odin-service.sh configure navigation \
  runtime/maps/room_nav_test_02/deployment.yaml \
  --foxglove --enable-chassis
```

The managed process then starts and stops the pinned external MCU bridge with
navigation. Configuration does not start the service.
Configure the hardware diagnostic without a profile:

```bash
./scripts/odin-service.sh configure odometry
```

The managed launcher is headless. It does not accept `--visualize` or the
mapping camera diagnostic.

## Start and disconnect

Start the configured mode:

```bash
./scripts/odin-service.sh start
```

It is safe to close SSH after the service is active. Reconnect and inspect it:

```bash
./scripts/odin-service.sh status
./scripts/odin-service.sh logs
```

`logs` follows the journal. Press `Ctrl+C` to stop following logs; this does
not stop the Odin1 mode.

For mapping, keep the service active while you save:

```bash
./scripts/save-map.sh config/deployments/current_test_setup.yaml
```

Wait for the successful map-transfer message before you stop the service.

## Stop or change the mode

Stop the active mode cleanly:

```bash
./scripts/odin-service.sh stop
```

Then configure the next mode. Clear the saved selection when the robot must
remain fail-closed:

```bash
./scripts/odin-service.sh clear
```

The unit sends `SIGINT` to the named mode container and waits for Docker to
remove it before systemd finishes the stop. The unit uses `Restart=no`. A
failed hardware process stays failed for inspection. Read its journal, correct
the cause, and start it explicitly.

## Boot policy

Do not enable the unit at boot until the team accepts a separate startup and
motion-authorization design. In particular, do not use:

```text
systemctl enable odin1-nav.service
```

An unattended start can reserve a new mapping directory, reopen the Odin1, or
start navigation without an operator confirming the robot state.
