# 0032: Run the Auto-Aim Simulation in the Sim Image

- Status: proposed
- Date: 2026-10-05
- Extends: 0031

## Context

`scripts/run-autoaim.sh` builds and runs the auto-aim simulation
(`ros_ws/src/sentry_autoaim_sim`). It needs ROS 2 Humble, Gazebo Harmonic and
`ros_gz` on the host, because it sources `/opt/ros/${ROS_DISTRO}/setup.bash`. It
also builds two packages from a CV_Detection checkout on branch `gazebo-sim-CV`:
`cv_auto_aim_interfaces` and `yolo_cpp`.

Humble has no packages for Ubuntu 24.04. A developer on 24.04 therefore cannot
run the auto-aim simulation at all. ADR 0031 already solved the same problem for
the Odin1 simulation with a container.

`bootstrap.sh desktop` runs that container, but it starts `sentry_sim`, not the
auto-aim stack, and no service mounts CV_Detection.

`yolo_cpp` declares TensorRT, CUDA, DeepStream, Basler Pylon, RealSense and
GStreamer as optional. Each one degrades to a warning. The simulation replaces
the detector with ideal detections from Gazebo, so it never runs inference and
never opens a camera. Of the required packages, only OpenCV is missing from the
sim image.

## Decision

Add an `autoaim` stage to `docker/Dockerfile.sim` and an `autoaim` service to
`compose.sim.yaml`. The stage is the `dev` stage plus OpenCV. The service
bind-mounts the repository, the CV_Detection checkout (read-only) and the
results directory.

`scripts/run-autoaim-docker.sh` runs `scripts/run-autoaim.sh` inside that
container, unchanged. Three bind mounts put the container's
`ros_ws/build`, `install` and `log` in `ros_ws/docker_autoaim`. The container
build therefore never touches the native build directories, which keeps the
build separation that CMake absolute paths require, and the native launcher
needs no container-specific code.

The service declares no GPU runtime. `scripts/run-autoaim-docker.sh` adds one
`docker/compose.sim.gpu-*.yaml` file when the host has GPU access, as
`bootstrap.sh` does.

## Alternatives

- Add OpenCV to the `runtime` stage. Rejected because every Jetson would
  download it with the published image.
- Add a `--docker` option to `scripts/run-autoaim.sh`. Rejected for now because
  the native launcher stays unchanged and one file keeps the launch logic.
- Copy CV_Detection into an image and publish it. Rejected because the image
  would hold a 110 MB model directory, would need a rebuild for each
  CV_Detection commit, and would duplicate source whose branch is the source of
  truth.
- Install Humble on each host. Rejected for the reason in ADR 0031: Ubuntu
  24.04 and the Jetson host have no Humble packages.

## Effects

- Any Linux host with Docker runs the auto-aim simulation, with or without a
  GPU, with windows or headless.
- `scripts/run-autoaim.sh` and the native workflow do not change.
- The published runtime image, `bootstrap.sh` and `scripts/run-sim.sh` do not
  change.
- The auto-aim image is built on each host, because the sim image bakes the
  user ID. It is not pulled.
- A third set of workspace build directories exists, `ros_ws/docker_autoaim`.

## Open risks

- OpenCV is the only package this change adds. The first container build on a
  new host is the test of that claim.
- Without GPU access, Gazebo renders the Odin1 GPU lidar in software. The
  simulation runs with a lower real-time factor.
- The auto-aim image is not published, so a `yolo_cpp` build runs on each host.
