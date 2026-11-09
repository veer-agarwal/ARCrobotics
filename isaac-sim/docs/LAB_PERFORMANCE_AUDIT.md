# Lab performance audit — 2026-11-05

This checkout runs Gazebo Harmonic and ROS 2 Humble in Docker. The directory
name `isaac-sim` does not mean that NVIDIA Isaac Sim or GPU PhysX is running.

## Evidence from this lab PC

The host has an i9-11900K (8 cores / 16 threads), RTX 4090 (24 GiB), and about
30 GiB system RAM. A host-level `nvidia-smi` query succeeded with driver 570.207.
About 24 GiB RAM was available during inspection. The GPU sample was taken with
the simulator stopped and is not a runtime utilization measurement.

Both `nvidia-container-toolkit` and `libnvidia-container1` were absent from the
host package database. `nvidia-ctk` was not on PATH, and neither `/etc/cdi` nor
`/var/run/cdi` existed. The saved run
`runs/20261105-120153-jetson_autonomy/run.json` recorded `gpu_file: null` and a
Compose command with only `docker/compose.yaml`. That configuration passes no
NVIDIA GPU or rendering libraries into the container. The later live capture
confirmed software rendering. A working host driver alone does not provide
container graphics.

That run used `control_mode: full`, `autonomy_profile: validation`, and camera
enabled. The launcher, browser request, and CLI each forced Match Autonomy into
validation. This prevented the existing lighter profile from taking effect.

The same run's summary records HP set to 50 as a **manual bookmark**, rather
than a referee test input. `jetson_autonomy.yaml` disables referee integration,
while full control starts the ROS referee and behavior nodes internally.
The dashboard bridge therefore did not subscribe to behavior or forward the
operator's HP changes. This explains both absent behavior text and lack of
HP-triggered retreat without assuming the production policy is broken.

The MCU log repeatedly alternates between an open and closed obstacle-cloud
safety gate, roughly 1.4 seconds per cycle near the end of the run. Closed
gates explicitly send zero velocity. This is evidence of a motion-blocking
condition, but not proof of its cause: cloud freshness, processing delay, and
obstacle proximity must be checked together. Preserve the safety timeout and
collision monitor while diagnosing it.

The original backend log is empty. Historical Orin measurements in
`AUTONOMY_RUNTIME.md` are not lab-PC benchmarks. Docker queries from the agent's
terminal were blocked by sudo authentication; another terminal's `sudo -v`
does not transfer its tty cache.

## Full-camera lab baseline

`runs/lab-diagnostic-yVX8hkmt` contains the operator's live capture. Ogre reports
`llvmpipe (LLVM 15.0.7, 256 bits)` and the container has no `/dev/nvidia*` or
`/dev/dri`. Docker uses `runc`, with no GPU requests, CPU quota, CPU affinity
restriction, or memory limit. Over 19.54 wall seconds the world advances 2.70
seconds: RTF 0.138, or about 7.2 times slower than real time.

Ten process samples average 455.68% container CPU (100% = one logical CPU).
Gazebo accounts for 284.19%, including 185.04% in software-rendering threads;
dashboard bridge 15.10%; gimbal emulator 12.36%; swerve controller 10.86%;
the two cloud filters 16.79%; OctoMap 3.89%. These are standby measurements,
not patrol-load measurements. Faster simulation increases other nodes' work
per wall second, so subtracting the software renderer is not a forecast of
post-GPU CPU utilization.

The capture confirms repeated STANDBY / FAULT_STALE_STATE transitions. The
original referee published at 2 Hz simulated time, about one message every
3.6 wall seconds at this RTF; mission and dashboard expire input after 1.5
wall seconds. The simulation test source now publishes at 5 Hz wall time.
No production dependency files or freshness thresholds are changed. If the
simulator clock stops, the dashboard still rejects control based on clock
freshness. Pausing physics does not freeze the injected referee heartbeat.

Match Autonomy now defaults to 100 Hz wall-clock-bounded ROS clock delivery
in both camera profiles. The 1 ms physics step, 30 Hz camera, 15 Hz LiDAR,
navigation, and MCU safety limits remain unchanged. Explicit `ros_clock_hz=0`
or `ARC_ROS_CLOCK_HZ=0` restores every-tick delivery for comparison. Validation
outside Match Autonomy keeps its original default.

## After GPU setup and timing changes

`runs/lab-diagnostic-jJA99V7i` verifies the full-camera Validation profile in
Match Autonomy with the NVIDIA overlay, an active clock-throttle process, and
Ogre reporting `NVIDIA GeForce RTX 4090/PCIe/SSE2`. The captured interval has
19.736 simulated seconds in 19.811 wall seconds: RTF 0.9962, versus 0.1382
before. That is 7.21 times faster for this standby workload.

| Metric | Before | After |
|---|---:|---:|
| Container CPU, 100% = one logical CPU | 455.68% | 360.02% |
| Gazebo CPU, including rendering | 284.19% | 95.55% |
| Dashboard bridge CPU | 15.10% | 32.02% |
| Obstacle filter CPU | 8.72% | 24.49% |
| Mapping filter CPU | 8.07% | 15.81% |
| Simulation real-time factor | 0.1382 | 0.9962 |
| Host GPU utilization, single snapshot | 8% | 42% |

Container CPU falls 21.0%, and Gazebo CPU falls 66.4%, while the world runs
about 7.2 times faster. Other nodes process more data per wall second as
simulation speed rises. GPU percentages include desktop work and are single
snapshots rather than interval averages. The CPU figures exclude host Docker
Compose. This comparison combines GPU setup and timing changes; it does not
isolate the contribution of each change.

The after-capture contains only STANDBY behavior/mission state, without the
earlier repeated FAULT_STALE_STATE transitions. It is not a running-match or
HP-to-retreat acceptance result. Start Match, patrol/navigation under load,
and HP-triggered retreat still require live verification. The obstacle filter
also reports replaced queued clouds; this remains worth checking during
motion even though standby simulation is now near real time.

## Changes in this audit

- Operator mode exposes Scenario, with Battle Practice and Autonomy Practice.
- Selecting Match Autonomy enables referee integration in the resolved
  scenario. Launch flags, bridge subscriptions, dashboard inputs, and behavior
  telemetry consequently agree on the ROS test source.
- Match Autonomy honors the selected Practice or Validation runtime. Practice
  omits the POV camera and wheel diagnostic and limits ROS clock delivery to
  100 Hz. Its mission manager and behavior dispatcher remain enabled. Physics,
  cloud filters, mapping, navigation, and safety algorithms stay as configured.
- Behavior text includes the node's detail, such as goal acceptance or failure.
  Missing telemetry produces an explanation rather than an empty line.
- Missing Docker GPU integration emits a startup warning on desktop Linux.
- `scripts/diagnose_lab.sh` captures host/container graphics configuration,
  recent container logs, and a 20-second process/world-statistics sample.
  It supports sudo-only Docker without running the entire script as root.

Restart the Python launcher and reload the page after applying these changes.
Changing files does not reconfigure a simulation that is already running.

## Restore GPU rendering first

Run on the **lab host**, with ArcSim and other Docker containers stopped:

```sh
bash scripts/setup_lab_gpu.sh
```

The script authenticates sudo in that terminal, installs the official NVIDIA
package repository and Container Toolkit, backs up existing Docker daemon
configuration, registers the NVIDIA runtime, restarts Docker, and checks GPU
visibility using the existing ArcSim image. If installation fails, retain the
terminal error; do not assume GPU configuration completed. This host setup
cannot be performed from the agent's separately authenticated terminal.

For the manual procedure, install NVIDIA Container
Toolkit following [NVIDIA's installation guide](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
The guide includes the package repository setup; do not assume the Ubuntu
default repository supplies the package. Once the package is installed:

```sh
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
sudo docker info --format '{{json .Runtimes}}'
```

Restarting Docker affects its containers. The runtime listing should include
`nvidia`. Restart `./arc`; a new run should record `gpu-runtime.yaml` in
`run.json`. Check its captured `renderer.txt` for NVIDIA / RTX 4090 rather
than `llvmpipe` or `softpipe`. GPU passthrough selection alone is not proof of
the renderer actually used. Gazebo's [headless rendering guide](https://gazebosim.org/api/sim/8/headless_rendering.html)
explains the Ogre2 EGL path: headless still renders camera and GPU LiDAR.

## Capture a reproducible runtime sample

In the launcher terminal, run `sudo -v` before `./arc`. In the dashboard choose
Autonomy Practice, Match Autonomy, Practice runtime. Start Simulation and then
Start Match. With the current normalized 0–100 HP scale, test HP 25, then 100.
The XML strategy uses minimum HP 63; low HP requests `RECOVER_HOME`, and a healthy running match can request
`APPROACH_OBJECTIVE`. Check behavior detail and actual robot motion as well as
the HP number. A requested goal does not prove successful navigation.

In a **second host terminal**, from the repo root:

```sh
sudo -v
bash scripts/diagnose_lab.sh
```

The script prints a unique directory under `runs/`. It does not start, stop,
change HP, or send goals. If the simulator is stopped, it saves host evidence
only. For a running simulation, retain `renderer.txt`, `processes.jsonl`,
`gz-stats.txt`, `container.log`, and `run.json`. The container's temporary Ogre
log otherwise disappears when its `--rm` container exits.

Compare separate 20-second windows for idle, healthy patrol, and HP-triggered
retreat, then repeat with Validation if POV is needed. Keep the same world,
spawn, goals, and background workload. From world statistics compute
`RTF = delta(sim_time) / delta(real_time)` across the interval. RTF 0.2 means
one simulated second takes five wall seconds. Process CPU 100% means one
logical CPU's execution time, not the whole machine. Compare sensor cloud
arrival and safety gate state alongside RTF; a startup readiness pass does not
prove sustained real-time operation.

`diagnostics/measure_runtime.py UNIQUE_LABEL` also measures a ready Autonomy
Practice run's CPU and RTF over 20 seconds. It requires sudo in its terminal.
The older Battle profiling scripts assume plain Docker access and start a
separate launcher session; they are not the recommended sudo-only lab path.

## What belongs on the GPU

| Work | Current path | Next action |
|---|---|---|
| Camera and GPU LiDAR rendering | Ogre2 graphics; requires container GPU access | Restore NVIDIA graphics runtime first |
| Dashboard camera JPEG | CPU encoding; camera renders 30 Hz even if dashboard requests fewer frames | Use Practice when POV is unnecessary; measure before changing camera rate |
| Gazebo physics and collision | Current Gazebo physics engine on CPU | Profile physics threads before changing timestep or engine |
| Production cloud filters and OctoMap | CPU implementations | Measure their share after fixing rendering; GPU conversion requires algorithm/code changes and parity checks |
| Nav2 planning, control, safety | CPU implementations | Keep safety behavior intact; optimize only measured bottlenecks |
| Current aim detections | Ideal ground-truth detections | No real image detector inference to move to CUDA in this path |
| ROS clock/transport and dashboard requests | CPU messaging, serialization, HTTP | Use existing clock throttle and capture latency before further tuning |

Launching another process or setting a CUDA environment variable does not
move these CPU algorithms onto the GPU. Avoid a physics-engine migration or
rewriting production filters until interval measurements show the remaining
bottleneck after graphics access is restored. No lab-PC speedup or live
HP-to-retreat acceptance is claimed by this code audit alone.
