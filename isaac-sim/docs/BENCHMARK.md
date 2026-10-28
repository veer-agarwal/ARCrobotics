# Gazebo AGX performance qualification

Gazebo is the maintained backend. This benchmark measures it on the AGX;
the former ManiSkill stub and installability probe have been retired.

## Gate 1: can it run there at all

Read-only probes; they install nothing.

```bash
./arc bench gate1 gazebo
```

**Gazebo** comes from ArcSim's image (`docker/Dockerfile`, derived from the
`controls_odin1_nav` simulator image). On arm64 it builds `ros_gz` from source.
ADR 0031 in `controls_odin1_nav` lists the arm64 build and GPU LiDAR rendering
on the AGX as not yet verified. Gate 1 passes
when `./arc bootstrap` and then `./arc check --live` pass on the AGX.

## Gate 2: does it present the contract

One Sentry. The cloud, IMU, odometry, `/clock` and camera topics appear with
the contract's names, frames and rates (`./arc check --live`).
Use `./arc check --autonomy` for the production navigation chain.

## Gate 3: performance

Run only for backends that pass gates 1 and 2.

### Holding it fair

- The same arena geometry and scenario across repeats.
- One Sentry with the same sensors: 240 x 180 LiDAR at 15 Hz, IMU at 200 Hz,
  640 x 480 camera at 30 Hz.
- Headless. The same physics rate target and the same ROS publishing path.
- The same scripted `/cmd_vel` trace, once the drive trace exists; until then,
  the robot stands still.
- `sudo nvpmodel -m 0` (MAXN) and `sudo jetson_clocks`. Start only after the
  temperature is steady.
- Record the container base and JetPack version.
- 60 s warm-up, a 600 s measured window, 3 repeats. Use consistent host conditions between repeats.

### Configurations (`bench/configs.yaml`)

| Config | Load | Runnable today |
|---|---|---|
| A | physics only | Gazebo |
| B | + Odin1 LiDAR and IMU | Gazebo |
| C | + RGB camera | Gazebo |
| D | all Phase 1 sensors | Gazebo |
| E | D + nav and CV on the same AGX, because in deployment they share it | blocked: combined Nav2/CV benchmark workload not configured |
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

- **E** needs a combined workload; standalone production autonomy already passes.
- **F** needs multi-robot spawning.
- A **driving trace**: until `arc` can play one, runs measure a standing robot,
  which understates the physics and LiDAR load of a moving one.

## AGX slowdown investigation

On 2026-10-26 the operator reported physical AGX startup and `check --autonomy`
passing, but poor interaction: 75–95% total CPU, 10.7/30.7 GB RAM, no swap,
4–55% GPU and about 55°C. The provided per-process percentages are lifetime,
single-core averages; they cannot establish the largest current bottleneck.

With ArcSim stopped, run **one operation** from the updated checkout on the
AGX from its terminal (Docker authentication stays in that terminal):

```bash
./arc bootstrap && python3 bench/run.py --investigate --duration 60 --warmup 15
```

This uses the existing benchmark runner, Docker stack and launch files. It saves
`runs/<timestamp>-performance/` and shuts down its runs, including on interruption.
It refuses to interrupt an already running simulator. No power-mode, driver or
host-package changes are made. Use the same command on both revisions for a
controlled comparison; don't compare interval samples with lifetime `ps` averages.

Stages: A idle; B base Gazebo/robot/ROS; C sensors; D production cloud processing
and mapping; E full autonomy without dashboard bridge; F full autonomy with
bridge and the dashboard's service calls at browser cadence. B deliberately keeps
baseline motor/odometry/transport nodes, so it is **not pure physics cost**.
The diagnostic-only `profile_mapping_only` launch argument isolates D; normal
launch defaults and sensor rates are unchanged. C retains the solo sensor noise;
D–F retain the existing noise-free autonomy baseline. E/F use the actual `./arc` path.

Each stage retains host/individual-thread CPU deltas, process RSS, raw system/GPU
samples, ROS serialized-payload bandwidth and wall-time rates, and `/clock`-based
RTF. Thread CPU is percent of one core; process RSS repeats per thread and must
not be summed across threads. ROS subscribers add measurement overhead, identical
across comparable stages. Startup logs retain graph evidence. F records Start
acknowledgement and map/camera/status **service** latency, without browser drawing
or network latency; a visual browser check is still required. Renderer logs are
captured when present. Missing GPU readings remain missing, not zero.

The final step runs existing `./arc check --autonomy`, retaining its complete log
and result. `report.json` identifies the hottest threads and per-stage resource
and latency measurements. Share the whole performance directory; no manual log
interpretation is required. The normal dashboard still provides numeric/map-click
goals through the production goal interface.

Source-level changes under investigation: remove per-frame Docker probes from
map/POV/control HTTP paths, single background container-health probe, prevent
overlapping status polls, retry missing scene geometry, skip hidden-tab map/POV
polling, use native occupancy counting, and omit unused aim-evaluation logging in
autonomy. No AGX performance improvement is claimed until measured.
