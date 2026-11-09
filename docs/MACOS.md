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
| Real-time factor | about 1.0 with a GPU | lower: the camera and LiDAR render on the CPU. Use Headless mode and the practice profile |
| Docker access | sudo | Docker/Rancher Desktop, no sudo |
| Gazebo / RViz windows | X11 socket | optional XQuartz over TCP (`host.docker.internal:0`) |
| Dashboard to bridge | direct on 127.0.0.1 | through `bridge_relay` (`docker exec`), unless Docker Desktop host networking is on |
| Compiler jobs | up to 8 (amd64), 2 (arm64) | 1 when the Docker VM has under 8 GB, else 2 |

Nothing in this guide changes how the simulation behaves. It only changes how
the container is started on a Mac.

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

In the dashboard, prefer **Headless / Testing**. Visual mode works too, but the
**Open Gazebo** / **Open RViz** buttons need XQuartz (below).

## 3. Optional: Gazebo and RViz windows (XQuartz)

1. `brew install --cask xquartz`, then log out and back in.
2. XQuartz > Settings > Security: tick **Allow connections from network
   clients**. Restart XQuartz.
3. Start `./arc` from a terminal where `echo $DISPLAY` prints something.

`./arc` then passes `DISPLAY=host.docker.internal:0` into the container and
runs `xhost +localhost` for the run (and `-localhost` when it ends).

This is **experimental**. RViz renders in software inside the container and
works. The Gazebo GUI (Ogre 2) needs OpenGL 3.3, which XQuartz's GLX does not
provide, so expect **Open Gazebo** to fail. Use the dashboard's tactical map
and robot POV instead, or Foxglove with host networking on.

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
| RTF far below 1, gates time out | CPU rendering with few CPUs | more CPUs for the Docker VM; Headless mode; Autonomy Practice profile |
| Open RViz: `cannot open display` | XQuartz not running or not accepting network clients | section 3 |
| Foxglove cannot connect | host networking is off | Docker Desktop > Settings > Resources > Network. Rancher Desktop: not available yet |
