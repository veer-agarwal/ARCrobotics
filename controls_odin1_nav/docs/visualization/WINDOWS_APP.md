# Connect to a Jetson Desktop with Windows App

Windows App displays a separate XFCE desktop from a team Jetson. An SSH
tunnel protects the RDP connection. The Jetson does not expose its RDP port on
Wi-Fi.

The remote session uses the same Linux account, files, terminals, ROS tools,
and applications as an SSH shell. It does not change or mirror NVIDIA's
physical GNOME desktop. CUDA computation still runs on the Jetson. A GUI in
the XRDP virtual display can have less graphics acceleration than the
physical desktop.

Last reference test: 2026-08-16.

The reference Jetson opened the sealed `room_nav_test_02` map and its
60,115-point source cloud in RViz without an Odin connected. XRDP used Mesa
`llvmpipe`, not NVIDIA-accelerated OpenGL. RViz used approximately three CPU
cores, and the container used approximately four CPU cores during the sample.
RViz exited with `SIGSEGV` during `Ctrl+C` shutdown, after the other ROS
processes stopped cleanly. Use this path for short inspections, not sustained
heavy visualization.

## Configure a Jetson once

Run these commands on the Jetson host from the repository root:

```bash
cd ~/Documents/Controls_Odin1_Nav
./scripts/setup-remote-desktop.sh
```

The installer:

- installs XRDP, Xorg support, and a separate XFCE session;
- leaves NVIDIA desktop files and each user's `.xsessionrc` unchanged;
- binds XRDP only to Jetson `127.0.0.1:3389`;
- enables XRDP at boot; and
- verifies the listener and services.

The installer does not create users, change passwords, or change SSH
authentication. It is safe to run again.

## Connect from a Mac

Install **Windows App** from the Mac App Store. Microsoft previously called
this application Microsoft Remote Desktop.

Start the SSH tunnel in a Mac terminal. Replace `ACCOUNT` and `JETSON_IP`:

```bash
ssh -L 13389:127.0.0.1:3389 ACCOUNT@JETSON_IP
```

Keep that terminal open. Authenticate with the Jetson password or an existing
SSH key.

In Windows App:

1. Add a PC with the name `127.0.0.1:13389`.
2. Connect to the PC.
3. Accept the XRDP certificate warning.
4. Select `Xorg` if a session choice appears.
5. Enter the same Jetson account name and its Linux password.

The first login can take several seconds while XFCE creates the user's remote
desktop settings.

## Optional SSH aliases

Add aliases to the client file `~/.ssh/config` when one person uses the same
Jetson frequently:

```sshconfig
Host team-jetson
    HostName JETSON_IP
    User ACCOUNT
    IdentityFile ~/.ssh/TEAM_KEY
    IdentitiesOnly yes

Host team-jetson-desktop
    HostName JETSON_IP
    User ACCOUNT
    IdentityFile ~/.ssh/TEAM_KEY
    IdentitiesOnly yes
    LocalForward 13389 127.0.0.1:3389
    ExitOnForwardFailure yes
    ServerAliveInterval 30
    ServerAliveCountMax 3
```

Then start the tunnel on the client:

```bash
ssh -N team-jetson-desktop
```

Do not commit a private SSH key, account password, or device-specific address
to this repository.

## Run this project

Open a terminal in the remote XFCE desktop. Run project commands from the
repository root:

```bash
cd ~/Documents/Controls_Odin1_Nav
./scripts/preflight.sh --probe-odin
```

Run a mode without `--visualize` when the desktop needs to stay responsive.
Use `--visualize` only when you need RViz:

```bash
./scripts/run.sh planning \
  runtime/maps/room_nav_test_02/deployment.yaml --visualize
```

Navigation mode can publish velocity commands. Read the
[navigation guide](../navigation/NAVIGATION.md) before you use it.

## Stop the connection

Stop the project command in its Jetson terminal with `Ctrl+C`. Close the
Windows App session. Then press `Ctrl+C` in the client terminal that runs the
SSH tunnel.

Stopping the tunnel does not stop a project process on the Jetson.

## Fault isolation

### Windows App cannot connect

On the client, verify that the tunnel command is still running. In another
client terminal, check its local port:

```bash
nc -vz 127.0.0.1 13389
```

The expected result is `succeeded`.

### The Jetson address changed

Find the address from the Jetson serial console or router. Use the new address
in the SSH command or update `HostName` in the client's SSH configuration.

### The remote desktop closes after login

Check the service and session logs from the client:

```bash
ssh ACCOUNT@JETSON_IP \
  'journalctl -u xrdp -u xrdp-sesman -n 100 --no-pager'
```

Run the installer again to restore the project XRDP launcher and settings. Do
not patch NVIDIA's `.xsessionrc`.

### RViz is slow

Turn off dense point-cloud displays that are not required. Run the project
headless when visualization is not necessary. The proposed Foxglove workflow
is not implemented. See [Foxglove](FOXGLOVE.md).
