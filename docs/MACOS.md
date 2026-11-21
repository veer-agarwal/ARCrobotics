# Running ArcSim on macOS (Apple silicon)

ArcSim runs on a Mac the same way it runs on Linux: `./arc` on the host, ROS 2
and Gazebo in the `arc-sim:humble` container, the dashboard in your browser.
It needs a Docker engine in a Linux VM: **Docker Desktop**, or **Rancher
Desktop** with the dockerd (moby) engine. This port was developed on Rancher
Desktop on an Apple silicon Mac; Docker Desktop is expected to work the same way.

What is different on a Mac:

| | Linux lab PC | Mac |
|---|---|---|
| Image | amd64, ros_gz from apt | arm64, ros_gz built from source (same path as the Jetson; slow first build) |
| GPU | NVIDIA runtime / CDI / WSL overlay | none: the Mac's Docker VM passes no GPU to Linux containers. `docker/gpu-macos.yaml` selects Mesa llvmpipe |
| Real-time factor | about 1.0 with a GPU | 0.3-1.0 (measured below): sensors render on the CPU. Results are correct in sim time, only slower |
| Docker access | sudo | Docker/Rancher Desktop, no sudo |
| Gazebo / RViz windows | X11 socket | rendered in the container, shown in macOS Screen Sharing (VNC); no XQuartz |
| Dashboard to bridge | direct on 127.0.0.1 | through `bridge_relay` (`docker exec`), unless Docker Desktop host networking is on |
| Compiler jobs | up to 8 (amd64), 2 (arm64) | 1 when the Docker VM has under 8 GB, else 2 |

The production code under test is the same as on a lab PC. A Mac changes how
the container starts, plus a short list of settings that make up for running
slower than real time ([macOS-only settings](#macos-only-settings)).

## 1. Set up (once)

1. Install **Docker Desktop for Mac (Apple silicon)** or **Rancher Desktop**
   (Preferences > Container Engine: dockerd (moby)), and start it.
   - Memory and CPUs (Docker Desktop: Settings > Resources; Rancher Desktop:
     Preferences > Virtual Machine): at least 4 GB (8 GB recommended) and 4
     or more CPUs. The camera and LiDAR are rendered on these CPUs. Other
     containers you run (databases, for example) share this memory.
   - Rancher Desktop only: Preferences > Virtual Machine > Volumes must be
     **9p** (QEMU) or **virtiofs** (VZ), not reverse-sshfs. With
     reverse-sshfs, symlinks in the shared repository cannot be read from a
     container, and the workspace build fails with `Could not create
     symlink`. Docker Desktop needs no change.
   - Optional, Settings > Resources > Network > **Enable host networking**
     (Docker Desktop 4.34 or later). With it, Foxglove (`ws://localhost:8765`)
     and the dashboard bridge are reachable from the Mac directly. Without it,
     the dashboard still works through the relay; only Foxglove is unreachable.
2. Add an SSH key to your GitLab account (`ssh -T git@gitlab.com` greets you).
3. From the repository:

   ```bash
   bash scripts/setup_macos.sh
   ```

   It checks the host, the Docker VM and its file sharing, and creates
   `.venv/` with PyYAML.
   `./arc` uses `.venv/` automatically when it exists. The script installs
   no system software and changes no settings.

## 2. Build and run

```bash
./arc bootstrap
./arc
```

`bootstrap` fetches the pinned dependencies into `deps/` and builds the
arm64 image. The arm64 image compiles ros_gz from source, so the first build
takes much longer than on a lab PC. One `ros_gz_bridge` compiler job peaks
near 3 GB, and the Mac's Docker VM has no swap, so `./arc` uses one job when
the VM has under 8 GB and two otherwise. `ARC_BUILD_JOBS` overrides that;
raise it only if the VM has about 3 GB free per job:

```bash
ARC_BUILD_JOBS=4 ./arc bootstrap
```

After a `git pull`, run `./arc bootstrap` again: it reuses the image and
rebuilds only the changed packages (about 2 minutes on a Mac).

In the dashboard, prefer **Headless / Testing** for speed. Pick **Visual /
Interactive** when you want the Gazebo or RViz window (below).

## 3. Gazebo and RViz windows

Start the run in **Visual / Interactive** mode, then press **Open Gazebo** or
**Open RViz** in the dashboard (or `./arc view gazebo`, `./arc view rviz`).
The window opens in **Screen Sharing**, the VNC viewer built into macOS. It
connects to a password ./arc prints, which is new for every run. Nothing to
install: no XQuartz.

How it works: XQuartz cannot give a container OpenGL above 1.4 (RViz needs 1.5,
the Gazebo GUI 3.3), so each window renders inside the container instead, on a
virtual display (Xvfb, Mesa llvmpipe, OpenGL 4.5) of its own: RViz on `:91`,
served over VNC on port 5901, Gazebo on `:92`, port 5902. The VNC servers
listen on the container's loopback only. Rancher Desktop forwards those ports
to the Mac by itself; elsewhere `./arc` forwards them through `docker exec`
(`arc_sim/stream_relay.py`). Stopping the run closes everything.

Both windows render on the CPU, like the sensors: each takes one to two of the
VM's CPUs and redraws at a few frames per second. With both open the Battle
Practice world slowed to about 5% of real time on an 8-CPU VM (Gazebo's corner
readout shows it). Open one when you need to look, and close it after
(File > Quit in RViz, the menu in Gazebo).

## Measured on a Mac

Apple silicon (10 cores, 24 GB), Rancher Desktop QEMU VM with 8 CPUs and 12 GB,
9p file sharing, 2026-11-09:

| Check | Result |
|---|---|
| `./arc bootstrap` (first build, 2 jobs) | image and workspace built; all 8 packages |
| Host unit tests | all pass (Linux-desktop and GNU-only tests skipped) |
| `./arc check --live scenarios/check_opponent_spin.yaml` | ALL CHECKS PASSED; RTF 0.46 (Odin1 cloud 10.0 Hz, IMU 400.1 Hz in sim time) |
| `./arc check --autonomy` | PASS: production Nav2, mapping and MCU adapter drove the patrol; 0 safety-gate closures |
| Dashboard: Battle Practice, Manual WASD | ready in about 4 min (first start also builds the shooter); holding W drove the Sentry 0.56 m through the production MCU adapter; Stop Simulation cleans up |
| Fresh clone: `setup_macos.sh`, `./arc bootstrap`, headless start | all pass; workspace built in 7.5 min (image reused) |
| `jetson_autonomy` real-time factor | 0.55 with box visuals (0.1 with the CAD meshes) |
| Dashboard: Battle Practice, Match Autonomy, Validation runtime (with MR !4's rule editor) | ready in about 7 min; Set Running started the patrol; HP 100 switched to retreat home; editing the rule to HP below 50 and Apply (revision 1, applied live) returned to patrol |
| Open RViz / Open Gazebo (Visual Battle Practice) | both render (OpenGL 4.5, llvmpipe) and show in Screen Sharing; each window costs 1-2 CPUs |

With 6 CPUs the auto-aim check ran at 0.27. More CPUs for the VM help directly.

## macOS-only settings

Each applies only when `./arc` runs on a Mac (`arc_sim/hostgpu.py` host kind
`macos`); Linux, WSL and the Jetson are unchanged.

| Setting | Why | Override |
|---|---|---|
| `docker/gpu-macos.yaml`: Mesa llvmpipe | no GPU in the Docker VM | none |
| Fast DDS profile `docker/fastdds-large-data.xml` (16 MB shared memory) | 1.3 MB clouds overflowed the 512 KB default segment and were lost over UDP | none |
| Sentry box visuals (`cad_visuals:=false`) | the CAD meshes made software LiDAR rendering 5x slower | `ARC_CAD_VISUALS=true` |
| MCU adapter freshness limits at their maximum (safety cloud 2.0 s, echo 1.0 s, command 0.5 s) | wall-clock limits; at a fraction of real time the gate held the chassis at zero | none |
| ROS CLI probe timeouts at least 45 s | one `ros2` CLI call takes 6-9 s in the VM with the autonomy graph, 27 s with Battle Practice in Match Autonomy (46 nodes) | none |
| Speed floor in `./arc check --live` 0.1 (not 0.8) | no GPU; the floor still catches a stalled world | `--min-rtf` |
| Compiler jobs 1 below 8 GB of VM memory | a `ros_gz_bridge` job peaks near 3 GB, no swap | `ARC_BUILD_JOBS` |
| Gazebo / RViz windows over VNC (section 3) | XQuartz's OpenGL is too old for both | none |

The adapter limits are the one setting that touches production behavior: on a
Mac the safety gate tolerates older clouds than on the robot. Don't use a Mac
run to judge that gate.

## Limits

- **No GPU.** RTF depends on how many CPUs the Docker VM has. Results from a
  Mac are fine for logic, behavior trees, dashboard and integration work. Do
  not use them for timing, aim-quality or performance numbers: measure those
  on the lab PC (docs/PERFORMANCE.md, docs/LAB_PERFORMANCE_AUDIT.md).
- **Files under `/Users`** are shared into the VM by default (Docker and
  Rancher Desktop), so a clone anywhere in your home directory works.
- **Host unit tests** (`.venv/bin/python -m pytest tests/unit`) pass on a Mac.
  Tests that need a Linux desktop (`/tmp/.X11-unix`) or GNU coreutils on the
  host are skipped.

## When something goes wrong

| You see | Why | Do this |
|---|---|---|
| `Python 3 with PyYAML is required` | no `.venv` yet | `bash scripts/setup_macos.sh` |
| `Could not create symlink` in the workspace build | reverse-sshfs file sharing (Rancher Desktop) | switch Volumes to 9p or virtiofs (section 1), `rm -rf workspace`, `./arc bootstrap` |
| `groupadd: GID '20' already exists` during the image build | an image built before this fix | `git pull`, then `./arc bootstrap` again |
| bootstrap sits at `Starting >>> ros_gz_bridge` for hours, or is killed | the Docker VM is out of memory (no swap) | more VM memory, stop other containers, or `ARC_BUILD_JOBS=1` |
| RTF far below 1, gates time out | CPU rendering with few CPUs, or CAD visuals on | more CPUs for the Docker VM; leave `ARC_CAD_VISUALS` unset; Headless mode |
| a run is much slower than usual | something else on the Mac is busy (a big build, another test suite) | let it finish; the VM shares the Mac's cores |
| readiness gates take ~15 min each; checks time out (`./arc` warns about Low Power Mode) | Low Power Mode or battery throttles the Mac, and the Docker VM stalls | turn off Low Power Mode (System Settings > Battery), plug in, run again |
| Open RViz / Open Gazebo: `This run is in Headless / Testing mode` | windows need a Visual run | stop it, start it in Visual / Interactive |
| Screen Sharing asks for a password | the one for this run | the password `./arc view` printed (also in `runs/<run>/run.json`, `vnc_password`) |
| Foxglove cannot connect | host networking is off | Docker Desktop > Settings > Resources > Network. Rancher Desktop: not available yet |
