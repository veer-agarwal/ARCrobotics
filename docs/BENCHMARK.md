# AGX Benchmark: Gazebo versus ManiSkill/SAPIEN

The backend is chosen by this benchmark, run on the Jetson AGX Orin that will
carry the simulator. Agree the pass criteria below **before** running it, so
the result cannot be argued afterwards.

## Gate 1: can it run there at all

Read-only probes; they install nothing.

```bash
./arc bench gate1 gazebo
./arc bench gate1 maniskill
```

**Gazebo** comes from the `controls_odin1_nav` simulator image. On arm64 that
image builds `ros_gz` from source. ADR 0031 in that repository lists the arm64
build and GPU LiDAR rendering on the AGX as not yet verified. Gate 1 passes
when `./arc bootstrap` and then `./arc check --live` pass on the AGX.

**ManiSkill** (`TR-Simulation-ARCTIC-2026`) asks for Ubuntu 22.04, ROS 2
Humble, Python 3.10, a Vulkan GPU, `torch` and `mani_skill==3.0.0b22`. The
probe asks pip whether binary wheels for `mani_skill`, `sapien`, `torch` and
`coacd` exist for the AGX's architecture and Python. If SAPIEN has no aarch64
wheel, ManiSkill cannot run there without a source build, and that answers
gate 1.

Save each probe's output:

```bash
./arc bench gate1 maniskill > bench/results/gate1-maniskill-$(hostname).txt
```

## Gate 2: does it present the contract

One Sentry. The cloud, IMU, odometry, `/clock` and camera topics appear with
the contract's names, frames and rates (`./arc check --live`). ManiSkill needs
an adapter first; it does not exist yet.

## Gate 3: performance

Run only for backends that pass gates 1 and 2.

### Holding it fair

- The same arena geometry. Both backends read `arc_arena.sdf` boxes;
  ManiSkill converts from its rotated frame (see `docs/CONVENTIONS.md`).
- One Sentry with the same sensors: 240 x 180 LiDAR at 15 Hz, IMU at 200 Hz,
  640 x 480 camera at 30 Hz.
- Headless. The same physics rate target and the same ROS publishing path.
- The same scripted `/cmd_vel` trace, once the drive trace exists; until then,
  the robot stands still.
- `sudo nvpmodel -m 0` (MAXN) and `sudo jetson_clocks`. Start only after the
  temperature is steady.
- The same container base and JetPack for both.
- 60 s warm-up, a 600 s measured window, 3 repeats. Reboot between backends.

### Configurations (`bench/configs.yaml`)

| Config | Load | Runnable today |
|---|---|---|
| A | physics only | Gazebo |
| B | + Odin1 LiDAR and IMU | Gazebo |
| C | + RGB camera | Gazebo |
| D | all Phase 1 sensors | Gazebo |
| E | D + nav and CV on the same AGX, because in deployment they share it | blocked: nav and CV not wired into `arc` |
| F | D + 2 and 4 sensor-free scripted robots, a scaling probe | blocked: multi-robot not implemented |

```bash
python3 bench/run.py A            # 3 x 600 s; --repeats 1 --duration 120 for a quick look
python3 bench/run.py D --dry-run  # print what it would run
./arc bench summarize             # bench/results/*.json -> bench/RESULTS.md
```

### What is recorded, per run

| Metric | Source |
|---|---|
| Real-time factor (sim seconds per wall second) | the existing `smoke_check.py` |
| Delivered rate of every enabled sensor, against `/clock` | the existing `smoke_check.py` |
| Startup: to container, first `/clock`, all topics, first data; total | `arc up` readiness gates |
| CPU mean and peak, RAM peak | `tegrastats` on Jetson, `/proc` elsewhere |
| GPU load; GPU memory (unified on Jetson: total RAM is the number) | `tegrastats`, `nvidia-smi` |
| Power, peak temperature | `tegrastats` |
| Container CPU and memory | `docker stats` |
| Stability: started, still running at the end, error lines in the log | `arc`, backend log |
| JetPack, L4T, power mode, and the `arc.repos` pins | recorded in each result |

### Pass criteria (proposed; agree before running)

- Real-time factor at least 1.0 in D, and at least 0.8 in E.
- Every contract rate within 15 % of its target, against `/clock`.
- No crash and no restart in a 30-minute soak at D.
- Startup to `READY` under 120 s once the image is built.

## Not measured yet

- **E** needs nav and CV wired into `arc`.
- **F** needs multi-robot spawning.
- **ManiSkill gates 2 and 3** need its adapter, and they wait on its gate 1.
- A **driving trace**: until `arc` can play one, runs measure a standing robot,
  which understates the physics and LiDAR load of a moving one.
