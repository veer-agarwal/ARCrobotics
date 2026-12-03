# ArcSim architecture and source map

Updated 2026-10-22 against the current working tree, including uncommitted files.
This is the canonical architecture guide; [QUICKSTART](../QUICKSTART.md) contains
operator and AGX instructions. Package references cover model-development details; the dashboard is the team entry point.

## Ownership and runtime

One ArcSim dashboard owns one Gazebo world and simulation clock. Production code
uses Stable pins in `arc.repos` or an explicitly selected Local Controls checkout, is mounted read-only, and is built
inside the existing Docker workspace. ArcSim owns simulated hardware, models,
scenarios and operator controls. It does not modify production repositories.

```mermaid
flowchart TD
    UI[ArcSim dashboard / arc CLI] --> Scenario[Scenario validation]
    Scenario --> Backend[Gazebo backend / Docker]
    Backend --> World[One Gazebo world and clock]
    World --> Sensors[LiDAR / camera / IMU]
    Sensors --> Filters[Production cloud filters]
    Filters --> Map[Production OctoMap and occupancy relay]
    Map --> Nav[Production Nav2]
    Goal[Dashboard goal / RViz] --> Nav
    Nav --> Safety[Velocity smoother / collision monitor]
    Safety --> Adapter[Production MCU serial adapter]
    Adapter --> MCU[Virtual MCU PTY]
    MCU --> Motors[Swerve controller and Gazebo joints]
    Motors --> World
    World --> Pose[Explicit ideal Odin output emulator]
    Pose --> Planar[Production planar robot frame]
    Planar --> Nav
    Sensors --> Views[Tactical map / robot POV]
    Views --> UI
```

### Autonomy boundary

`scenarios/jetson_autonomy.yaml` selects the production integration in
`simulation/sentry_sim/sentry_sim/autonomy.py`. It composes the pinned production
navigation and mapping launch files, overrides simulation time, omits physical
USB acquisition / saved Odin map loading, and uses the existing MCU adapter path.
Hardware `run-managed.sh`, `run.sh` and systemd services are not executed: they
own a different deployment container and physical devices.

| Boundary | Input → output | Owner |
|---|---|---|
| Sensor transport | Gazebo rays → `/odin1/cloud_raw`, camera and IMU | Gazebo + ros_gz |
| Localization output | private `/arc/odin/pose_truth` → `/odin1/odometry{,_highfreq}`, `odom → imu` | Explicit ArcSim device emulator; physical Odin estimator absent |
| Body frame | Odin odometry → `/robot/odometry`, `odom → base_footprint`, `imu → turret_link` | Production `planar_robot_frame.py` |
| Navigation QoS | `/robot/odometry` → reliable `/arc/nav/odometry` | Standard `topic_tools` relay; pose and timestamps unchanged |
| Obstacle processing | raw cloud → `/odin1/cloud_obstacles`, `/odin1/cloud_clearing`, restamped obstacles | Production filters/restamper |
| Mapping | raw cloud → `/mapping/cloud_filtered` → calibrated OctoMap → `/map` | Production mapping/filter/relay |
| Goal | dashboard numeric/map-click goal → `/goal_pose` → NavigateToPose | Existing production `foxglove_nav_goal.py` |
| Velocity | `/cmd_vel_nav` → `/cmd_vel_smoothed` → `/cmd_vel` | Production Nav2, smoother, collision monitor |
| Actuation | `/cmd_vel` → serial PTY → `/arc/vmcu/cmd_vel` → wheel joints | Production MCU adapter + virtual MCU + simulated motors |
| Decisions | referee inputs + dashboard ammo → XML rules → XML strategy → Nav2 actions + `/mission/state` | ArcSim BehaviorTree.CPP executor in Match Autonomy; production mission policy retained in Navigation validation |

The November 5 XML migration is detailed in [XML strategy](XML_STRATEGY.md).
Match Autonomy replaces the Python policy/dispatcher pair with `sentry_tree`;
it omits the operator-goal relay so mission navigation has one owner.
Rule boxes in `sentry_rules.xml` choose the action; `sentry_match.xml` keeps
the guards, actions and poses.

The emulator retains the complete static TF set for late subscribers. Model TF
is private before filtering; production owns the body/IMU transforms. `/clock`
is shared. Nav2 owns velocity in the autonomy scenario; manual driving is disabled.
Costmap padding and cost scaling come from the Controls deployment profile. The footprint
is the simulated robot's 0.58 m square with no padding, inflation is capped at 0.33 m and the collision stop
margin at 0.04 m when the profile's footprint is larger than the simulated body. The autonomy baseline adds zero range noise; other scenarios retain
the existing noise model. No map is prefilled from arena truth.

### Aim, shooting and operator controls

Auto-aim scenarios reuse production CV tracker, processor, solver and optionally
the serial gimbal bridge. `gt_armor_detector.py` supplies ideal detections; actual
camera-image detection is not established. `typec_gimbal_emulator.py` and
`typec_serial.py` emulate the board/serial endpoint, not the production solver.
The host dashboard proxies the container ROS bridge, including live POV and state.
Keyboard entry points are selected by the backend. Legacy standalone teleop has
different bindings and pitch/latch functions; it is not interchangeable with the
production-path operator controller and must not run alongside Nav2.

The attributed RMOSS ProjectileShooter source and manual-fire integration remain
in this tree, optional at build time. They are excluded from autonomy acceptance;
that passing run does not validate shooting. `/aim/hit` is analytical aim scoring,
separate from physical contacts. Dashboard HP/ammo/heat remain placeholders, not
referee authorization. Gazebo is the only registered backend; the unused
ManiSkill stub/probe were retired.

### Startup, shutdown and evidence

`arc` → `arc_sim/cli.py` (or `launcher.py`) → scenario/backend → Docker entrypoint
→ ROS launch → readiness gates → virtual MCU/production adapter/dashboard bridge.
`entry.sh` sources Humble, ARM64 ros_gz when present, and the built workspace.
Builds include both simulator packages and production CV/autonomy/mission messages.
Dependencies are read-only; build products live in `workspace/`.

`arc check --autonomy` builds, starts, checks production processes/TF/ownership,
sends a dashboard goal, measures motion/clearance/stopping, records evidence and
shuts down in its cleanup block. The 2026-10-21 run
`20261021-202555-autonomy-verification-mswhb_yp` passed: about 12 cm goal error,
64 cm minimum robot-center-to-box-surface clearance, and commands observed through
the production MCU adapter. This is host validation, not physical AGX validation.

Sudo-only Docker is retained. Closing the browser does not stop the simulator;
use Stop, `arc down`, or launcher Ctrl+C. Readiness indicates successful startup,
not permanent health. The simulator does not claim physical Odin SLAM, sensor
noise robustness, real-camera CV, autonomous match strategy or complete referee rules.

## Stable and local production sources

The existing dashboard passes source mode/path as arguments to `arc up`.
`cli._configure_sources` validates pinned Stable dependencies or selects an existing
Controls working tree. `repos.controls_snapshot` hashes package contents including
untracked files. `cli._build_selected_sources` compares the saved build manifest,
using `entry.sh build-controls` for changed packages after the initial full build.
A changed interface package conservatively rebuilds all three Controls packages.
Source changes during a build prevent startup.

Compose mounts the selected workspace at `/arc/workspace` and selected Controls
checkout read-only at `/deps/controls_odin1_nav`. Stable uses `workspace/`; Local
uses `workspace/local/<path-hash>/`. Production launch/config imports and direct
MCU execution therefore resolve to the same selected checkout. No controller is
copied or reimplemented. Run records preserve source hashes and the chosen mode;
Reset Scenario preserves them. Verification checks Docker mount provenance and the
actual adapter process and mapping binary before testing the parameter-limited
Gazebo motion. Live Local-mode verification remains pending.

## Native ARM64 deployment

The same Dockerfile/Compose stack builds natively on amd64 and arm64. The current
base is `ros:humble-ros-base-jammy`. ARM64 uses OSRF Harmonic packages and builds
pinned `ros_gz` from source; unsupported CPU architectures are rejected. Compiler
parallelism is bounded by `ARC_BUILD_JOBS` (ARM64 default 2); colcon builds packages
sequentially. `entry.sh` rejects architecture-marker mismatches and foreign ELF
files in unmarked install trees before sourcing their environment.

The selected production source trees contain no precompiled ELF binaries. Controls
mapping builds against OctoMap/PCL; the RMOSS shooter builds against native gz-sim8.
Python packages use distribution packages. Hardware Odin/Pylon SDKs are outside the
selected build. TensorRT 8 inference is explicitly disabled for this ideal-detector
baseline; adding real image inference requires separate JetPack/TensorRT qualification.

Jetson uses the existing NVIDIA runtime/CDI overlays; software-only fallback is
refused there. `check --autonomy` saves host and container environment evidence
alongside navigation results and allows longer native ARM build time. JetPack 6 /
L4T 36 is the qualification target. The operator reported physical AGX startup and autonomy acceptance passing on
2026-10-26. Interactive performance remains poor; plugin/GUI qualification and
post-optimization CPU/GPU/RTF measurements remain outstanding. See the existing
[benchmark procedure](BENCHMARK.md#agx-slowdown-investigation).

## Folder and file inventory

Every existing repository-owned source folder and file is listed below. Generated
runtime trees and external checkouts are described separately rather than listing
thousands of dependency/build/cache files. Files already deleted in the working
tree are not presented as active. Python package markers are retained intentionally.

### Repository root

Top-level entry point, dependency pins and project guides.

| File | Responsibility |
|---|---|
| [.gitattributes](../.gitattributes) | Repository file handling attributes. |
| [.gitignore](../.gitignore) | Generated/local file exclusions. |
| [CURRENT_STATUS.md](../CURRENT_STATUS.md) | Current status |
| [QUICKSTART.md](../QUICKSTART.md) | Quick Start |
| [README.md](../README.md) | ARC Simulator |
| [ROADMAP.md](../ROADMAP.md) | Roadmap |
| [arc](../arc) | Executable entry point into arc_sim.cli. |
| [arc.repos](../arc.repos) | Exact production dependency commits. |
| [arc.tracking.repos](../arc.tracking.repos) | Branches used to propose reviewed dependency updates. |

### `arc_sim/`

Host-side CLI, dashboard, lifecycle and scenario integration; no ROS runtime required.

| File | Responsibility |
|---|---|
| [__init__.py](../arc_sim/__init__.py) | ARC simulator: integration, not copies. |
| [checks.py](../arc_sim/checks.py) | Host-side checks of a run's outputs. The live checkers that need ROS run in the container (arc_sim/backends/gazebo.py check_commands); these read files the run wrote to runs/<run>/. |
| [cli.py](../arc_sim/cli.py) | ./arc: one command for the ARC simulator. |
| [contract.py](../arc_sim/contract.py) | The simulator-to-stack contract: load it, resolve names, render the doc. |
| [docker.py](../arc_sim/docker.py) | How to call Docker on this machine, and how to start the backend so its own Docker calls work. |
| [hostgpu.py](../arc_sim/hostgpu.py) | Which GPU overlay the ArcSim container needs on this host, and X display access. |
| [launcher.html](../arc_sim/launcher.html) | Single operator/developer dashboard page, including tactical map, POV and goals. |
| [launcher.py](../arc_sim/launcher.py) | ./arc with no command: the ArcSim dashboard. |
| [match.py](../arc_sim/match.py) | Game state for the dashboard: an ArcSim-owned PLACEHOLDER, not a referee. |
| [metrics.py](../arc_sim/metrics.py) | Live metrics for the dashboard, read on the host from files a run writes. |
| [minischema.py](../arc_sim/minischema.py) | A small JSON Schema validator for the subset scenarios/schema.json uses. |
| [parity.py](../arc_sim/parity.py) | ./arc parity: the real-vs-simulated interface report. |
| [paths.py](../arc_sim/paths.py) | Where things are. Pure standard library. |
| [ptyrun.py](../arc_sim/ptyrun.py) | Run a command on a pseudo-terminal and copy its output to a log file. |
| [repos.py](../arc_sim/repos.py) | Fetch, inspect and re-pin the dependency repositories. |
| [runs.py](../arc_sim/runs.py) | One directory per run: the resolved scenario, logs and state. |
| [runsummary.py](../arc_sim/runsummary.py) | One summary per run, from the files the run left in runs/<id>/. |
| [scenario.py](../arc_sim/scenario.py) | Load, validate and resolve a scenario file. |

### `arc_sim/backends/`

Backend command construction and capability checks.

| File | Responsibility |
|---|---|
| [__init__.py](../arc_sim/backends/__init__.py) | Simulator backends. Each one runs a scenario behind the same contract. |
| [gazebo.py](../arc_sim/backends/gazebo.py) | Gazebo backend: ArcSim's own simulator packages, in ArcSim's own container. |

### `arc_sim/sources/`

Read authoritative arena/model geometry for host views.

| File | Responsibility |
|---|---|
| [__init__.py](../arc_sim/sources/__init__.py) | Python package marker. |
| [field_geometry.py](../arc_sim/sources/field_geometry.py) | Read the 2026 arena box geometry out of the Gazebo world file. |
| [sentry_dims.py](../arc_sim/sources/sentry_dims.py) | Read the Sentry dimensions out of the Gazebo xacro. |

### `bench/`

Optional performance qualification tools; not the startup path.

| File | Responsibility |
|---|---|
| [RESULTS.md](../bench/RESULTS.md) | Benchmark results |
| [collect.sh](../bench/collect.sh) | Sample system load once a second into a CSV, for DURATION seconds. bench/collect.sh OUT.csv DURATION [CONTAINER] On a Jetson it records tegrastats (CPU, RAM, GPU load, power, temperatures) verbatim plus parsed  |
| [configs.yaml](../bench/configs.yaml) | Configuration data for bench. |
| [run.py](../bench/run.py) | Run one benchmark configuration and write one JSON result per repeat. |
| [summarize.py](../bench/summarize.py) | Turn bench/results/*.json into bench/RESULTS.md, one row per run. |

### `bench/installability/`

Read-only platform/package availability probes.

| File | Responsibility |
|---|---|
| [check_common.sh](../bench/installability/check_common.sh) | Read-only: nothing here installs, builds or changes the machine. |
| [check_gazebo.sh](../bench/installability/check_gazebo.sh) | Gate 1 for the Gazebo backend: can this machine build and run the existing Gazebo Sentry simulation? Read-only. Run on the AGX:  ./arc bench gate1 gazebo Gazebo Harmonic + ros_gz come from the controls_odin1_na |

### `bench/results/`

Saved benchmark result destination.

| File | Responsibility |
|---|---|
| [.gitkeep](../bench/results/.gitkeep) | Retain an otherwise empty source directory. |

### `bench/scenarios/`

Controlled benchmark workloads.

| File | Responsibility |
|---|---|
| [bench_a.yaml](../bench/scenarios/bench_a.yaml) | Benchmark A: physics only, no sensors. |
| [bench_b.yaml](../bench/scenarios/bench_b.yaml) | Benchmark B: + Odin1 LiDAR and IMU. |
| [bench_c.yaml](../bench/scenarios/bench_c.yaml) | Benchmark C: + RGB camera 640x480 at 30 Hz. |
| [bench_d.yaml](../bench/scenarios/bench_d.yaml) | Benchmark D: all Phase 1 sensors. |

### `contract/`

Topic/frame/interface declarations and parity requirements.

| File | Responsibility |
|---|---|
| [CONTRACT.md](../contract/CONTRACT.md) | Simulator-to-Stack Contract |
| [interfaces.yaml](../contract/interfaces.yaml) | Configuration data for contract. |
| [parity.yaml](../contract/parity.yaml) | Configuration data for contract. |

### `docker/`

One runtime image, entrypoint and host-specific GPU overlays.

| File | Responsibility |
|---|---|
| [Dockerfile](../docker/Dockerfile) | Humble/Harmonic tools; native ARM64 ros_gz source-build branch. |
| [compose.yaml](../docker/compose.yaml) | Container mounts, ROS domain, networking and entrypoint. |
| [entry.sh](../docker/entry.sh) | Entrypoint of the ArcSim container. Sources ROS 2, ros_gz (built from source on arm64) and the ArcSim workspace, then runs the command. entry.sh build          build simulation/ and the CV packages into /arc/wo |
| [gpu-cdi.yaml](../docker/gpu-cdi.yaml) | Configuration data for docker. |
| [gpu-macos.yaml](../docker/gpu-macos.yaml) | Docker Desktop on a Mac: no GPU, Mesa llvmpipe software rendering. |
| [gpu-runtime.yaml](../docker/gpu-runtime.yaml) | Configuration data for docker. |
| [gpu-wsl.yaml](../docker/gpu-wsl.yaml) | Configuration data for docker. |
| [versions.env](../docker/versions.env) | Pinned image and bridge build versions. |

### `docs/`

Architecture, operator and engineering references.

| File | Responsibility |
|---|---|
| [ARCHITECTURE.md](../docs/ARCHITECTURE.md) | Architecture |
| [BENCHMARK.md](../docs/BENCHMARK.md) | Gazebo AGX performance qualification |
| [CONVENTIONS.md](../docs/CONVENTIONS.md) | Conventions |
| [DASHBOARD.md](../docs/DASHBOARD.md) | The ArcSim dashboard |
| [MIGRATION.md](../docs/MIGRATION.md) | Migration: the simulator packages move into ArcSim |
| [PARITY.md](../docs/PARITY.md) | Hardware interface parity (P2) |
| [SCENARIOS.md](../docs/SCENARIOS.md) | Scenarios, resets and recordings |

### `docs/decisions/`

Historical architecture decisions; not extra launch systems.

| File | Responsibility |
|---|---|
| [0001-make-isaac-sim-a-standalone-repository.md](../docs/decisions/0001-make-isaac-sim-a-standalone-repository.md) | 0001: Make Isaac Sim a Standalone Repository |
| [0002-repurpose-as-the-arc-simulator.md](../docs/decisions/0002-repurpose-as-the-arc-simulator.md) | 0002: Repurpose This Repository as the ARC Simulator |
| [0003-own-the-simulator-packages.md](../docs/decisions/0003-own-the-simulator-packages.md) | 0003: Own the Simulator Packages |

### `rules/`

Placeholder game-state defaults, not implemented official referee rules.

| File | Responsibility |
|---|---|
| [arc2026.yaml](../rules/arc2026.yaml) | Configuration data for rules. |

### `scenarios/`

Runnable scenario data and validation schema.

| File | Responsibility |
|---|---|
| [camera_latency.yaml](../scenarios/camera_latency.yaml) | The operator camera image arrives 150 ms late and the ideal detections 100 ms late, while the opponent strafes. |
| [check_opponent_spin.yaml](../scenarios/check_opponent_spin.yaml) | The opponent spins at 3 rad/s in front of the Sentry; the configuration ./arc check --live validates against. |
| [close_range_duel.yaml](../scenarios/close_range_duel.yaml) | The Sentry 1.1 m from the opponent, which spins slowly; large plates in the image and fast angular rates. |
| [gimbal_delay.yaml](../scenarios/gimbal_delay.yaml) | Every aim_solution reaches the virtual Type C board 50 ms late, while the opponent strafes: how much does aim degrade? |
| [hardware_parity_smoke.yaml](../scenarios/hardware_parity_smoke.yaml) | The Sentry behind the production chassis adapter (chassis: mcu), camera on, opponent spinning at 3 rad/s: run ./arc parity --drive against it. |
| [jetson_autonomy.yaml](../scenarios/jetson_autonomy.yaml) | Production cloud filters, live OctoMap, Nav2 and MCU adapter. Ideal Odin pose and noise-free LiDAR range baseline; noisy-sensor robustness is unverified. Mission decisions have no goal dispatcher. |
| [lidar_dropout.yaml](../scenarios/lidar_dropout.yaml) | Thirty percent of Odin1 scans are lost and the rest arrive 50 ms late (ArcSim fault layer; production code unchanged). |
| [long_range_duel.yaml](../scenarios/long_range_duel.yaml) | The Sentry 4.1 m from the opponent across the field diagonal, clear of the barriers; small plates, the opponent strafes. |
| [lost_localization.yaml](../scenarios/lost_localization.yaml) | /robot/odometry gets 20 cm / 0.1 rad noise and freezes after 30 s. No production node consumes it in simulation yet: this exercises the dashboard and evaluators until Nav2 runs. |
| [occluded_target.yaml](../scenarios/occluded_target.yaml) | The opponent stands behind the blue barrier, fully hidden. Nothing should be detected or aimed at. |
| [opponent_spin.yaml](../scenarios/opponent_spin.yaml) | The opponent spins on the capture point at 6 rad/s (the "spinning top"); the auto-aim must hold on changing plates. |
| [opponent_strafe.yaml](../scenarios/opponent_strafe.yaml) | The opponent strafes left and right across the Sentry's view (1.3 m, 0.5 Hz) at 2 m. |
| [schema.json](../scenarios/schema.json) | Scenario structural schema. |
| [sensor_dropout.yaml](../scenarios/sensor_dropout.yaml) | The ideal detector drops 30 % of frames and delivers the rest 50 ms late while the opponent strafes. Simulation-side only; the LiDAR is unaffected. |
| [sentry_solo.yaml](../scenarios/sentry_solo.yaml) | One Sentry in the Red starting zone with its Odin1 LiDAR and IMU; no opponent. Drive it around the arena. |
| [sentry_vs_opponent.yaml](../scenarios/sentry_vs_opponent.yaml) | Red Sentry with auto-aim against the four-plate opponent; one controller drives both. |
| [stationary_defense.yaml](../scenarios/stationary_defense.yaml) | Hold position and defend: the opponent circles close to the capture point; do not drive the Sentry. |
| [target_lost_reacquire.yaml](../scenarios/target_lost_reacquire.yaml) | The opponent strafes behind the blue barrier and shows only at one end of its sweep: the tracker loses it and must pick it up again. |
| [worlds.yaml](../scenarios/worlds.yaml) | World metadata and named spawns. |

### `scenarios/planned/`

Unsupported/proposed scenarios retained as design inputs; not advertised as working.

| File | Responsibility |
|---|---|
| [gamepad_practice.yaml](../scenarios/planned/gamepad_practice.yaml) | Drive the Sentry with a game controller, with the same mapping, dead zones and speed modes as the operator remote. |
| [real_detector_spin.yaml](../scenarios/planned/real_detector_spin.yaml) | The production YOLO detector on the simulated camera image instead of the ideal detector, against a spinning opponent. |
| [real_detector_strafe.yaml](../scenarios/planned/real_detector_strafe.yaml) | The production YOLO detector on the simulated camera image, against a strafing opponent. |

### `simulation/`

Simulator-owned ROS packages, device emulators, operator bridge and live checks.

| File | Responsibility |
|---|---|
| [README.md](../simulation/README.md) | simulation/ |

### `simulation/arc_checks/`

Live checks run within the existing container.

| File | Responsibility |
|---|---|
| [check_autonomy.py](../simulation/arc_checks/check_autonomy.py) | Live acceptance of real Jetson consumers, with explicit ideal Odin emulation. |
| [check_chassis_response.py](../simulation/arc_checks/check_chassis_response.py) | Chassis command response: command /cmd_vel like a controller, measure what the simulated Sentry does. MOVES THE ROBOT (./arc parity --drive only). |
| [check_gimbal_parity.py](../simulation/arc_checks/check_gimbal_parity.py) | Gimbal interface parity: does the virtual Type C board present gimbal/attitude and consume aim_solution the way stm32_serial_bridge and the Type C board do? Listens only. |
| [check_sensor_parity.py](../simulation/arc_checks/check_sensor_parity.py) | Sensor interface parity: what production consumers would receive from the simulated Odin1 and camera, against the robot's interface. Listens only. |
| [check_shooter.py](../simulation/arc_checks/check_shooter.py) | Fire the Sentry's real Gazebo shooter at the real opponent armor and an intervening obstacle. |

### `simulation/arc_dashboard/`

ROS telemetry and operator-command bridge for the single host dashboard.

| File | Responsibility |
|---|---|
| [dashboard_bridge.py](../simulation/arc_dashboard/dashboard_bridge.py) | ArcSim dashboard bridge: one ROS node in the simulator container. |
| [dashboard_state.py](../simulation/arc_dashboard/dashboard_state.py) | Dashboard-shaped state, from the latest simulation messages. Pure Python, no ROS and no numpy, so it is unit-tested on the host (tests/unit/test_dashboard_state.py). |

### `simulation/arc_hardware/`

Virtual chassis hardware and fault injection.

| File | Responsibility |
|---|---|
| [fault_relay.py](../simulation/arc_hardware/fault_relay.py) | ArcSim fault relay: republishes simulated hardware topics on their real names with injected faults (faults.Channel). Started by ./arc only when a scenario's faults block turns a channel on; otherwise the s… |
| [faults.py](../simulation/arc_hardware/faults.py) | ArcSim fault model, per channel. Pure Python, no ROS (tests/unit/test_faults.py). |
| [virtual_mcu.py](../simulation/arc_hardware/virtual_mcu.py) | ArcSim virtual MCU: the Sentry's MCU radar PTY, simulated (chassis: mcu). |
| [vmcu.py](../simulation/arc_hardware/vmcu.py) | The firmware side of the Sentry's MCU radar PTY, for simulation. Pure Python, no ROS (tests/unit/test_vmcu.py). |

### `simulation/sentry_autoaim_sim/`

Opponent, ideal detection, aim evaluation and gimbal simulation package.

| File | Responsibility |
|---|---|
| [CMakeLists.txt](../simulation/sentry_autoaim_sim/CMakeLists.txt) | Package build/install rules and optional native targets. |
| [README.md](../simulation/sentry_autoaim_sim/README.md) | sentry_autoaim_sim |
| [package.xml](../simulation/sentry_autoaim_sim/package.xml) | ROS package dependencies and metadata. |

### `simulation/sentry_autoaim_sim/config/`

ROS/Gazebo bridge and node configuration.

| File | Responsibility |
|---|---|
| [autoaim_bridge.yaml](../simulation/sentry_autoaim_sim/config/autoaim_bridge.yaml) | Configuration data for simulation/sentry_autoaim_sim/config. |
| [camera.yaml](../simulation/sentry_autoaim_sim/config/camera.yaml) | Configuration data for simulation/sentry_autoaim_sim/config. |
| [camera_bridge.yaml](../simulation/sentry_autoaim_sim/config/camera_bridge.yaml) | Configuration data for simulation/sentry_autoaim_sim/config. |
| [robot_bridge.yaml](../simulation/sentry_autoaim_sim/config/robot_bridge.yaml) | Configuration data for simulation/sentry_autoaim_sim/config. |
| [typec_sentry.yaml](../simulation/sentry_autoaim_sim/config/typec_sentry.yaml) | Configuration data for simulation/sentry_autoaim_sim/config. |
| [typec_sentry_main.yaml](../simulation/sentry_autoaim_sim/config/typec_sentry_main.yaml) | Configuration data for simulation/sentry_autoaim_sim/config. |

### `simulation/sentry_autoaim_sim/launch/`

ROS launch composition; called through the existing backend.

| File | Responsibility |
|---|---|
| [autoaim_sim.launch.py](../simulation/sentry_autoaim_sim/launch/autoaim_sim.launch.py) | Auto-aim simulation: the real CV_Detection tracker, processor and solver aiming the simulated Sentry's gimbal at a moving target, with ideal (or degraded) detections and the Type C gimbal control emulated. |
| [combined_sim.launch.py](../simulation/sentry_autoaim_sim/launch/combined_sim.launch.py) | The Sentry nav sim and the auto-aim sim in one launch: one Gazebo world, one Sentry, one Gazebo partition. |

### `simulation/sentry_autoaim_sim/rviz/`

Saved visualization layouts.

| File | Responsibility |
|---|---|
| [autoaim.rviz](../simulation/sentry_autoaim_sim/rviz/autoaim.rviz) | RViz display layout and tool configuration. |
| [combined.rviz](../simulation/sentry_autoaim_sim/rviz/combined.rviz) | RViz display layout and tool configuration. |

### `simulation/sentry_autoaim_sim/scripts/`

Executable ROS nodes, operator utilities and model tools.

| File | Responsibility |
|---|---|
| [aim_metrics.py](../simulation/sentry_autoaim_sim/scripts/aim_metrics.py) | Score an auto-aim run: every solution the aimer commands is checked against the TRUE plate at the time the predictor aimed for. RViz arrows, plottable topics, per-run CSV, one summary row per run. |
| [aim_target_driver.py](../simulation/sentry_autoaim_sim/scripts/aim_target_driver.py) | Move the simulated target robot along a trajectory (sentry_autoaim_sim.geometry.Trajectory). |
| [aim_truth_eval.py](../simulation/sentry_autoaim_sim/scripts/aim_truth_eval.py) | Measure the production aim solution against the armor-panel ground truth, in degrees and in metres. |
| [armor_truth_publisher.py](../simulation/sentry_autoaim_sim/scripts/armor_truth_publisher.py) | Publish exact Gazebo poses of the target's armor panels, as an array, on /sim/armor_truth. |
| [autoaim_control.py](../simulation/sentry_autoaim_sim/scripts/autoaim_control.py) | One interactive controller for a running auto-aim simulation: drive the Sentry and the target (robot 2, or the single plate) at the same time, spin the target, and switch it between manual driving and its au… |
| [check_camera_info.py](../simulation/sentry_autoaim_sim/scripts/check_camera_info.py) | Check a live rendered camera against its calibration: CameraInfo must match both the image and config/camera.yaml. |
| [check_gt_detections.py](../simulation/sentry_autoaim_sim/scripts/check_gt_detections.py) | Check the ground-truth detector against an independent projection, from the running simulation. |
| [check_plate_frame.py](../simulation/sentry_autoaim_sim/scripts/check_plate_frame.py) | Check the target's armor plate against CV_Detection's plate convention, from the running simulation. |
| [check_robot_target.py](../simulation/sentry_autoaim_sim/scripts/check_robot_target.py) | Check robot 2 (target:=robot) in a running simulation. One PASS/FAIL line per check, exit 1 on a FAIL. |
| [gt_armor_detector.py](../simulation/sentry_autoaim_sim/scripts/gt_armor_detector.py) | Ground-truth armor detector: publishes what CV_Detection's armor_detector_node would publish if its detections were perfect, so the real tracker / processor / solver run unchanged on simulated targets. |
| [measure_target_speed.py](../simulation/sentry_autoaim_sim/scripts/measure_target_speed.py) | Measure the target's actual speed in the running simulation, from the plate pose Gazebo publishes (/aim_target/plate_pose): the median of  / displacement /  / dt over 0.1 s windows (sim time), after the run star… |
| [save_camera_frame.py](../simulation/sentry_autoaim_sim/scripts/save_camera_frame.py) | Save one frame of the simulated camera (camera_mode:=gazebo) and measure the target plate in it. |
| [typec_gimbal_emulator.py](../simulation/sentry_autoaim_sim/scripts/typec_gimbal_emulator.py) | Simulated Jetson-to-Type-C link and Type C gimbal control for the auto-aim simulation. |

### `simulation/sentry_autoaim_sim/sentry_autoaim_sim/`

Reusable Python implementation shared by package executables.

| File | Responsibility |
|---|---|
| [__init__.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/__init__.py) | Python package marker. |
| [camera.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/camera.py) | Load the camera block (config/camera.yaml) and build the camera pose, for the detector, the metrics and the Gazebo camera alike. |
| [components.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/components.py) | Which parts of the auto-aim stack a run starts, resolved in one place. |
| [control.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/control.py) | State machine of the one interactive controller for a running auto-aim simulation. |
| [geometry.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/geometry.py) | Frames, target geometry, trajectories and ballistics shared by the auto-aim simulation nodes. |
| [layout.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/layout.py) | Where the Sentry stands in an auto-aim run, and where its camera and the target are from there. |
| [params.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/params.py) | Trajectory parameters shared by aim_target_driver.py and aim_metrics.py, so both nodes compute the same target motion from the same launch arguments. |
| [robot_model.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/robot_model.py) | SDF for robot 2: a solid, sensor-free opponent with four armor plates (target:=robot). |
| [target_model.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/target_model.py) | SDF for the target robot: a chassis box carrying one armor_plate (sentry_sim/models/armor_plate), moved kinematically by three world joints. |
| [target_motion.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/target_motion.py) | The simulated target's pose over time: one authority for automatic trajectories and for manual driving, and one place where a mode change happens. |
| [truth.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/truth.py) | Armor-panel ground truth from Gazebo, and the aim error measured against it. |
| [typec.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/typec.py) | Python port of the Type C board's vision command path (controls_typec, ROBOT_TYPE=sentry). |
| [typec_serial.py](../simulation/sentry_autoaim_sim/sentry_autoaim_sim/typec_serial.py) | Virtual Type C USB CDC endpoint for CV_Detection@c510a54. |

### `simulation/sentry_autoaim_sim/test/`

Package regression checks; not production nodes.

| File | Responsibility |
|---|---|
| [test_camera_calibration.py](../simulation/sentry_autoaim_sim/test/test_camera_calibration.py) | The rendered camera's calibration cannot drift from its image size. |
| [test_combined_launch.py](../simulation/sentry_autoaim_sim/test/test_combined_launch.py) | combined_sim.launch.py: autoaim_sim.launch.py with three different defaults, and its RViz view. No ROS, no Gazebo. |
| [test_components.py](../simulation/sentry_autoaim_sim/test/test_components.py) | Which parts an auto-aim run starts (sentry_autoaim_sim/components.py), and the launch arguments that choose them. No ROS, no Gazebo. |
| [test_control.py](../simulation/sentry_autoaim_sim/test/test_control.py) | The interactive controller's state machine (sentry_autoaim_sim/control.py) and the clock that gives the target a predictable pause and resume (params.TrajectoryClock). |
| [test_geometry.py](../simulation/sentry_autoaim_sim/test/test_geometry.py) | Frame conventions, plate geometry, trajectories and ballistics of sentry_autoaim_sim.geometry. |
| [test_keys.py](../simulation/sentry_autoaim_sim/test/test_keys.py) | Terminal keys for the controller: control.tokenize (escape sequences, arrow keys) and autoaim_control.read_keys (an escape sequence split across reads, a lone ESC). No ROS. |
| [test_layout.py](../simulation/sentry_autoaim_sim/test/test_layout.py) | Where the Sentry, its camera and the target are in an auto-aim run (sentry_autoaim_sim/layout.py). |
| [test_robot_model.py](../simulation/sentry_autoaim_sim/test/test_robot_model.py) | Robot 2, the four-plate opponent (sentry_autoaim_sim/robot_model.py), and the per-plate model copies (target_model.prepare_plate_model with an index). No ROS, no Gazebo. |
| [test_robot_motion.py](../simulation/sentry_autoaim_sim/test/test_robot_motion.py) | Robot 2's motion logic: world-frame keyboard driving, the anti-windup lead limit, take-over, and the velocity tracker that follows a commanded pose with blockable joints. No ROS, no Gazebo. |
| [test_target_motion.py](../simulation/sentry_autoaim_sim/test/test_target_motion.py) | Target mode transitions (sentry_autoaim_sim/target_motion.py): the live bugs, as tests. |
| [test_truth.py](../simulation/sentry_autoaim_sim/test/test_truth.py) | Armor-panel ground truth and the aim error measured against it (sentry_autoaim_sim/truth.py). |
| [test_typec_fixture.py](../simulation/sentry_autoaim_sim/test/test_typec_fixture.py) | The Python Type C port (accel_limited variant) must match the firmware snapshot in CV_Detection. |
| [test_typec_serial.py](../simulation/sentry_autoaim_sim/test/test_typec_serial.py) | Wire compatibility against the pinned production C++ implementation. |

### `simulation/sentry_sim/`

Sentry, arenas, sensors and motor simulation package.

| File | Responsibility |
|---|---|
| [.gitignore](../simulation/sentry_sim/.gitignore) | Generated/local file exclusions. |
| [CMakeLists.txt](../simulation/sentry_sim/CMakeLists.txt) | Package build/install rules and optional native targets. |
| [README.md](../simulation/sentry_sim/README.md) | sentry_sim |
| [package.xml](../simulation/sentry_sim/package.xml) | ROS package dependencies and metadata. |

### `simulation/sentry_sim/config/`

ROS/Gazebo bridge and node configuration.

| File | Responsibility |
|---|---|
| [gazebo_bridge.yaml](../simulation/sentry_sim/config/gazebo_bridge.yaml) | Configuration data for simulation/sentry_sim/config. |
| [gui.config](../simulation/sentry_sim/config/gui.config) | Gazebo model metadata or GUI layout. |
| [gui_lite.config](../simulation/sentry_sim/config/gui_lite.config) | Gazebo model metadata or GUI layout. |

### `simulation/sentry_sim/docs/`

Detailed package and demonstration notes.

| File | Responsibility |
|---|---|
| [DEMO.md](../simulation/sentry_sim/docs/DEMO.md) | Showing the sim at a meeting |
| [DETAILS.md](../simulation/sentry_sim/docs/DETAILS.md) | sentry_sim |

### `simulation/sentry_sim/launch/`

ROS launch composition; called through the existing backend.

| File | Responsibility |
|---|---|
| [gazebo_bridge.launch.py](../simulation/sentry_sim/launch/gazebo_bridge.launch.py) | Bridge the existing Gazebo sources to the Part 2 ROS interface. |
| [sim.launch.py](../simulation/sentry_sim/launch/sim.launch.py) | Launch Gazebo Harmonic with an arena, spawn the Sentry (+ Odin1), bridge topics, run the swerve controller and wheel odometry, and optionally RViz / Foxglove / a rosbag. |

### `simulation/sentry_sim/meshes/`

Robot visual assets; collisions are specified separately in models.

### `simulation/sentry_sim/meshes/cad/`

CAD assembly manifest and imported assets.

| File | Responsibility |
|---|---|
| [.gitkeep](../simulation/sentry_sim/meshes/cad/.gitkeep) | Retain an otherwise empty source directory. |
| [manifest.json](../simulation/sentry_sim/meshes/cad/manifest.json) | CAD part names, transforms and STL paths. |

### `simulation/sentry_sim/meshes/cad/parts/`

Individual CAD STL parts referenced by the manifest.

| File | Responsibility |
|---|---|
| [p000.stl](../simulation/sentry_sim/meshes/cad/parts/p000.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p001.stl](../simulation/sentry_sim/meshes/cad/parts/p001.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p002.stl](../simulation/sentry_sim/meshes/cad/parts/p002.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p003.stl](../simulation/sentry_sim/meshes/cad/parts/p003.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p004.stl](../simulation/sentry_sim/meshes/cad/parts/p004.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p005.stl](../simulation/sentry_sim/meshes/cad/parts/p005.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p006.stl](../simulation/sentry_sim/meshes/cad/parts/p006.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p007.stl](../simulation/sentry_sim/meshes/cad/parts/p007.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p008.stl](../simulation/sentry_sim/meshes/cad/parts/p008.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p009.stl](../simulation/sentry_sim/meshes/cad/parts/p009.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p010.stl](../simulation/sentry_sim/meshes/cad/parts/p010.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p011.stl](../simulation/sentry_sim/meshes/cad/parts/p011.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p012.stl](../simulation/sentry_sim/meshes/cad/parts/p012.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p013.stl](../simulation/sentry_sim/meshes/cad/parts/p013.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p014.stl](../simulation/sentry_sim/meshes/cad/parts/p014.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p015.stl](../simulation/sentry_sim/meshes/cad/parts/p015.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p016.stl](../simulation/sentry_sim/meshes/cad/parts/p016.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p017.stl](../simulation/sentry_sim/meshes/cad/parts/p017.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p018.stl](../simulation/sentry_sim/meshes/cad/parts/p018.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p019.stl](../simulation/sentry_sim/meshes/cad/parts/p019.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p020.stl](../simulation/sentry_sim/meshes/cad/parts/p020.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p021.stl](../simulation/sentry_sim/meshes/cad/parts/p021.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p022.stl](../simulation/sentry_sim/meshes/cad/parts/p022.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p023.stl](../simulation/sentry_sim/meshes/cad/parts/p023.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p024.stl](../simulation/sentry_sim/meshes/cad/parts/p024.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p025.stl](../simulation/sentry_sim/meshes/cad/parts/p025.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p026.stl](../simulation/sentry_sim/meshes/cad/parts/p026.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p027.stl](../simulation/sentry_sim/meshes/cad/parts/p027.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p028.stl](../simulation/sentry_sim/meshes/cad/parts/p028.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p029.stl](../simulation/sentry_sim/meshes/cad/parts/p029.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p030.stl](../simulation/sentry_sim/meshes/cad/parts/p030.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p031.stl](../simulation/sentry_sim/meshes/cad/parts/p031.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p032.stl](../simulation/sentry_sim/meshes/cad/parts/p032.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p033.stl](../simulation/sentry_sim/meshes/cad/parts/p033.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p034.stl](../simulation/sentry_sim/meshes/cad/parts/p034.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p035.stl](../simulation/sentry_sim/meshes/cad/parts/p035.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p036.stl](../simulation/sentry_sim/meshes/cad/parts/p036.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p037.stl](../simulation/sentry_sim/meshes/cad/parts/p037.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p038.stl](../simulation/sentry_sim/meshes/cad/parts/p038.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p039.stl](../simulation/sentry_sim/meshes/cad/parts/p039.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p040.stl](../simulation/sentry_sim/meshes/cad/parts/p040.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p041.stl](../simulation/sentry_sim/meshes/cad/parts/p041.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p042.stl](../simulation/sentry_sim/meshes/cad/parts/p042.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p043.stl](../simulation/sentry_sim/meshes/cad/parts/p043.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p044.stl](../simulation/sentry_sim/meshes/cad/parts/p044.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p045.stl](../simulation/sentry_sim/meshes/cad/parts/p045.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p046.stl](../simulation/sentry_sim/meshes/cad/parts/p046.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p047.stl](../simulation/sentry_sim/meshes/cad/parts/p047.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p048.stl](../simulation/sentry_sim/meshes/cad/parts/p048.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p049.stl](../simulation/sentry_sim/meshes/cad/parts/p049.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p050.stl](../simulation/sentry_sim/meshes/cad/parts/p050.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p051.stl](../simulation/sentry_sim/meshes/cad/parts/p051.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p052.stl](../simulation/sentry_sim/meshes/cad/parts/p052.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p053.stl](../simulation/sentry_sim/meshes/cad/parts/p053.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p054.stl](../simulation/sentry_sim/meshes/cad/parts/p054.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p055.stl](../simulation/sentry_sim/meshes/cad/parts/p055.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p056.stl](../simulation/sentry_sim/meshes/cad/parts/p056.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p057.stl](../simulation/sentry_sim/meshes/cad/parts/p057.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p058.stl](../simulation/sentry_sim/meshes/cad/parts/p058.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p059.stl](../simulation/sentry_sim/meshes/cad/parts/p059.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p060.stl](../simulation/sentry_sim/meshes/cad/parts/p060.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p061.stl](../simulation/sentry_sim/meshes/cad/parts/p061.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p062.stl](../simulation/sentry_sim/meshes/cad/parts/p062.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p063.stl](../simulation/sentry_sim/meshes/cad/parts/p063.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p064.stl](../simulation/sentry_sim/meshes/cad/parts/p064.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p065.stl](../simulation/sentry_sim/meshes/cad/parts/p065.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p066.stl](../simulation/sentry_sim/meshes/cad/parts/p066.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p067.stl](../simulation/sentry_sim/meshes/cad/parts/p067.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p068.stl](../simulation/sentry_sim/meshes/cad/parts/p068.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p069.stl](../simulation/sentry_sim/meshes/cad/parts/p069.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p070.stl](../simulation/sentry_sim/meshes/cad/parts/p070.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p071.stl](../simulation/sentry_sim/meshes/cad/parts/p071.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p072.stl](../simulation/sentry_sim/meshes/cad/parts/p072.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p073.stl](../simulation/sentry_sim/meshes/cad/parts/p073.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p074.stl](../simulation/sentry_sim/meshes/cad/parts/p074.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p075.stl](../simulation/sentry_sim/meshes/cad/parts/p075.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p076.stl](../simulation/sentry_sim/meshes/cad/parts/p076.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p077.stl](../simulation/sentry_sim/meshes/cad/parts/p077.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p078.stl](../simulation/sentry_sim/meshes/cad/parts/p078.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p079.stl](../simulation/sentry_sim/meshes/cad/parts/p079.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p080.stl](../simulation/sentry_sim/meshes/cad/parts/p080.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p081.stl](../simulation/sentry_sim/meshes/cad/parts/p081.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p082.stl](../simulation/sentry_sim/meshes/cad/parts/p082.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p083.stl](../simulation/sentry_sim/meshes/cad/parts/p083.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p084.stl](../simulation/sentry_sim/meshes/cad/parts/p084.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p085.stl](../simulation/sentry_sim/meshes/cad/parts/p085.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p086.stl](../simulation/sentry_sim/meshes/cad/parts/p086.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p087.stl](../simulation/sentry_sim/meshes/cad/parts/p087.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p088.stl](../simulation/sentry_sim/meshes/cad/parts/p088.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p089.stl](../simulation/sentry_sim/meshes/cad/parts/p089.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p090.stl](../simulation/sentry_sim/meshes/cad/parts/p090.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p091.stl](../simulation/sentry_sim/meshes/cad/parts/p091.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p092.stl](../simulation/sentry_sim/meshes/cad/parts/p092.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p093.stl](../simulation/sentry_sim/meshes/cad/parts/p093.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p094.stl](../simulation/sentry_sim/meshes/cad/parts/p094.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p095.stl](../simulation/sentry_sim/meshes/cad/parts/p095.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p096.stl](../simulation/sentry_sim/meshes/cad/parts/p096.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p097.stl](../simulation/sentry_sim/meshes/cad/parts/p097.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p098.stl](../simulation/sentry_sim/meshes/cad/parts/p098.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p099.stl](../simulation/sentry_sim/meshes/cad/parts/p099.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p100.stl](../simulation/sentry_sim/meshes/cad/parts/p100.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p101.stl](../simulation/sentry_sim/meshes/cad/parts/p101.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p102.stl](../simulation/sentry_sim/meshes/cad/parts/p102.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p103.stl](../simulation/sentry_sim/meshes/cad/parts/p103.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p104.stl](../simulation/sentry_sim/meshes/cad/parts/p104.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p105.stl](../simulation/sentry_sim/meshes/cad/parts/p105.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p106.stl](../simulation/sentry_sim/meshes/cad/parts/p106.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p107.stl](../simulation/sentry_sim/meshes/cad/parts/p107.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p108.stl](../simulation/sentry_sim/meshes/cad/parts/p108.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p109.stl](../simulation/sentry_sim/meshes/cad/parts/p109.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p110.stl](../simulation/sentry_sim/meshes/cad/parts/p110.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p111.stl](../simulation/sentry_sim/meshes/cad/parts/p111.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p112.stl](../simulation/sentry_sim/meshes/cad/parts/p112.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p113.stl](../simulation/sentry_sim/meshes/cad/parts/p113.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p114.stl](../simulation/sentry_sim/meshes/cad/parts/p114.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p115.stl](../simulation/sentry_sim/meshes/cad/parts/p115.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p116.stl](../simulation/sentry_sim/meshes/cad/parts/p116.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p117.stl](../simulation/sentry_sim/meshes/cad/parts/p117.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |
| [p118.stl](../simulation/sentry_sim/meshes/cad/parts/p118.stl) | Visual mesh; CAD part identity/pose comes from manifest.json. |

### `simulation/sentry_sim/meshes/wheels/`

Procedurally generated drivetrain visuals.

| File | Responsibility |
|---|---|
| [mecanum_wheel_left.stl](../simulation/sentry_sim/meshes/wheels/mecanum_wheel_left.stl) | Drivetrain visual mesh. |
| [mecanum_wheel_right.stl](../simulation/sentry_sim/meshes/wheels/mecanum_wheel_right.stl) | Drivetrain visual mesh. |
| [omni_wheel.stl](../simulation/sentry_sim/meshes/wheels/omni_wheel.stl) | Drivetrain visual mesh. |
| [swerve_module.stl](../simulation/sentry_sim/meshes/wheels/swerve_module.stl) | Drivetrain visual mesh. |
| [swerve_wheel.stl](../simulation/sentry_sim/meshes/wheels/swerve_wheel.stl) | Drivetrain visual mesh. |

### `simulation/sentry_sim/models/`

Reusable Gazebo model assets.

### `simulation/sentry_sim/models/armor_plate/`

Armor plate model and visual convention.

| File | Responsibility |
|---|---|
| [model.config](../simulation/sentry_sim/models/armor_plate/model.config) | Gazebo model metadata or GUI layout. |
| [model.sdf](../simulation/sentry_sim/models/armor_plate/model.sdf) | Gazebo model/world geometry and system configuration. |

### `simulation/sentry_sim/models/rm_projectile_17mm/`

Attributed optional projectile asset and license.

| File | Responsibility |
|---|---|
| [LICENSE](../simulation/sentry_sim/models/rm_projectile_17mm/LICENSE) | Upstream license / attribution; preserve when redistributing. |
| [model.config](../simulation/sentry_sim/models/rm_projectile_17mm/model.config) | Gazebo model metadata or GUI layout. |
| [model.sdf](../simulation/sentry_sim/models/rm_projectile_17mm/model.sdf) | Gazebo model/world geometry and system configuration. |

### `simulation/sentry_sim/rviz/`

Saved visualization layouts.

| File | Responsibility |
|---|---|
| [sentry.rviz](../simulation/sentry_sim/rviz/sentry.rviz) | RViz display layout and tool configuration. |

### `simulation/sentry_sim/scripts/`

Executable ROS nodes, operator utilities and model tools.

| File | Responsibility |
|---|---|
| [build_model.py](../simulation/sentry_sim/scripts/build_model.py) | Build the Sentry model files for a given drivetrain (CONTRACT.md v0.4 addendum). |
| [chase_cam.py](../simulation/sentry_sim/scripts/chase_cam.py) | Camera modes for the Gazebo GUI: third-person chase, first-person, free. |
| [check_odin1_cloud.py](../simulation/sentry_sim/scripts/check_odin1_cloud.py) | Check the live simulated Odin1 cloud against the Odin1 datasheet limits and the driver's point layout. |
| [check_part2_interfaces.py](../simulation/sentry_sim/scripts/check_part2_interfaces.py) | Passively sample Part 2 cloud and odometry; never publish movement commands. |
| [diagnose.sh](../simulation/sentry_sim/scripts/diagnose.sh) | sentry_sim diagnostics: versions, stale processes, env, model expansion, live gz + ROS checks. source install/setup.bash ros2 run sentry_sim diagnose.sh            # or: bash src/sentry_sim/scripts/diagnose.sh  |
| [drive_teleop.py](../simulation/sentry_sim/scripts/drive_teleop.py) | Standalone controller used by ArcSim for solo driving. |
| [gen_visuals.py](../simulation/sentry_sim/scripts/gen_visuals.py) | Generate urdf/sentry_visuals.xacro from the CAD mesh manifest (meshes/cad/manifest.json). |
| [gen_wheel_meshes.py](../simulation/sentry_sim/scripts/gen_wheel_meshes.py) | Generate the procedural drivetrain visual meshes (binary STL, meters) into meshes/wheels/. |
| [import_cad_meshes.py](../simulation/sentry_sim/scripts/import_cad_meshes.py) | Unpack the Onshape CAD mesh export (sentry_cad_meshes*.zip) into meshes/cad/ and regenerate urdf/sentry_visuals.xacro. |
| [odin1_cloud_relay.py](../simulation/sentry_sim/scripts/odin1_cloud_relay.py) | Republish the bridged Gazebo lidar cloud (/arc/sim/odin1/cloud_gz) as /odin1/cloud_raw in the Odin1 driver's point layout; started by sim.launch.py with the Odin1. |
| [odin_output_emulator.py](../simulation/sentry_sim/scripts/odin_output_emulator.py) | Ideal simulated Odin1 localization OUTPUT, not the physical onboard estimator. |
| [smoke_check.py](../simulation/sentry_sim/scripts/smoke_check.py) | Acceptance check for a running sentry_sim: clock, topic rates, TF tree, real-time factor and use_sim_time on every node. Prints one PASS/FAIL line per check and exits 1 on any failure. |
| [swerve_controller.py](../simulation/sentry_sim/scripts/swerve_controller.py) | Drive controller for the simulated Sentry (ROS 2 Humble, Gazebo Harmonic). |
| [wasd_teleop.py](../simulation/sentry_sim/scripts/wasd_teleop.py) | Keyboard teleop for the simulated Sentry (swerve drive + gimbal pitch). |
| [wheel_odometry.py](../simulation/sentry_sim/scripts/wheel_odometry.py) | Wheel odometry for the simulated Sentry chassis (ROS 2 Humble). |

### `simulation/sentry_sim/sentry_sim/`

Reusable Python implementation shared by package executables.

| File | Responsibility |
|---|---|
| [__init__.py](../simulation/sentry_sim/sentry_sim/__init__.py) | sentry_sim: pure-python helpers shared by the sentry_sim ROS 2 scripts. |
| [autonomy.py](../simulation/sentry_sim/sentry_sim/autonomy.py) | Simulation device substitutions for the pinned production launch descriptions. |
| [components.py](../simulation/sentry_sim/sentry_sim/components.py) | Which pieces a sim.launch.py run owns, and which sensors it builds, resolved in one place. |
| [namespacing.py](../simulation/sentry_sim/sentry_sim/namespacing.py) | The robot namespace of one sim.launch.py run: groundwork for several robots in one world. |
| [odin1_cloud.py](../simulation/sentry_sim/sentry_sim/odin1_cloud.py) | Pure-numpy repacking of the gpu_lidar cloud into the Odin1 driver layout (x y z, intensity u8, confidence u16, offset_time f32) and its fidelity limits. |
| [part2_validation.py](../simulation/sentry_sim/sentry_sim/part2_validation.py) | ROS-independent checks for ground-truth odometry samples; never commands motion. |
| [shooting.py](../simulation/sentry_sim/sentry_sim/shooting.py) | Interpret RMOSS shot/contact events; no physics or referee rules live here. |
| [swerve_kinematics.py](../simulation/sentry_sim/sentry_sim/swerve_kinematics.py) | Swerve-drive kinematics for the four-module Sentry chassis. |

### `simulation/sentry_sim/test/`

Package regression checks; not production nodes.

| File | Responsibility |
|---|---|
| [check_model.py](../simulation/sentry_sim/test/check_model.py) | Static model / config consistency check for sentry_sim (no ROS, no Gazebo needed). |
| [pybullet_drive_test.py](../simulation/sentry_sim/test/pybullet_drive_test.py) | Physics regression test of the Sentry URDF in PyBullet (no Gazebo / ROS needed). |
| [test_components.py](../simulation/sentry_sim/test/test_components.py) | Which shared pieces a sim.launch.py run owns (sentry_sim/components.py), and the launch arguments that choose them. No ROS, no Gazebo. |
| [test_drive_teleop.py](../simulation/sentry_sim/test/test_drive_teleop.py) | Key handling and ramping of scripts/drive_teleop.py (no terminal, no ROS). |
| [test_namespacing.py](../simulation/sentry_sim/test/test_namespacing.py) | The robot namespace argument of sim.launch.py (sentry_sim/namespacing.py). No ROS, no Gazebo. |
| [test_odin1_mount.py](../simulation/sentry_sim/test/test_odin1_mount.py) | Check the simulated Odin1 against shanghai_sentry.yaml and the Manifold datasheet. |
| [test_part2_interfaces.py](../simulation/sentry_sim/test/test_part2_interfaces.py) | Part 2 contract and odometry checks, runnable without ROS, Gazebo, or pytest. |
| [test_sensor_toggles.py](../simulation/sentry_sim/test/test_sensor_toggles.py) | Disabling a sensor removes it from the robot description, so Gazebo never creates the sensor. |
| [test_smoke_check.py](../simulation/sentry_sim/test/test_smoke_check.py) | The TF edges smoke_check.py expects by default, for the plain and the auto-aim robot. |

### `simulation/sentry_sim/third_party/`

Attributed external code, maintained with upstream provenance.

### `simulation/sentry_sim/third_party/rmoss_projectile/`

Optional RMOSS ProjectileShooter Harmonic port, license and attribution.

| File | Responsibility |
|---|---|
| [LICENSE](../simulation/sentry_sim/third_party/rmoss_projectile/LICENSE) | Upstream license / attribution; preserve when redistributing. |
| [NOTICE](../simulation/sentry_sim/third_party/rmoss_projectile/NOTICE) | Upstream license / attribution; preserve when redistributing. |
| [ProjectileShooter.cc](../simulation/sentry_sim/third_party/rmoss_projectile/ProjectileShooter.cc) | Optional attributed RMOSS projectile system implementation. |
| [ProjectileShooter.hh](../simulation/sentry_sim/third_party/rmoss_projectile/ProjectileShooter.hh) | Optional attributed RMOSS projectile system declaration. |

### `simulation/sentry_sim/urdf/`

Robot geometry, mount calibration and sensor definitions.

| File | Responsibility |
|---|---|
| [odin1.urdf.xacro](../simulation/sentry_sim/urdf/odin1.urdf.xacro) | Robot/model macro: odin1.urdf. |
| [sentry.urdf.xacro](../simulation/sentry_sim/urdf/sentry.urdf.xacro) | Robot/model macro: sentry.urdf. |
| [sentry_dims.xacro](../simulation/sentry_sim/urdf/sentry_dims.xacro) | Robot/model macro: sentry_dims. |
| [sentry_visuals.xacro](../simulation/sentry_sim/urdf/sentry_visuals.xacro) | Robot/model macro: sentry_visuals. |

### `simulation/sentry_sim/worlds/`

Gazebo arena geometry and its generator.

| File | Responsibility |
|---|---|
| [arc_arena.sdf](../simulation/sentry_sim/worlds/arc_arena.sdf) | Gazebo model/world geometry and system configuration. |
| [arc_sentry_tournament.sdf](../simulation/sentry_sim/worlds/arc_sentry_tournament.sdf) | Gazebo geometry of the ARC 2027 Sentry Tournament field, built like arc_arena.sdf. |
| [make_arena.py](../simulation/sentry_sim/worlds/make_arena.py) | Generate the ARC arena SDF from the field geometry definitions. |
| [test_arena.sdf](../simulation/sentry_sim/worlds/test_arena.sdf) | Gazebo model/world geometry and system configuration. |

### `tests/`

Host-side test package.

| File | Responsibility |
|---|---|
| [__init__.py](../tests/__init__.py) | Python package marker. |

### `tests/unit/`

CLI/backend/operator/data tests, including test-only external-command stand-ins.

| File | Responsibility |
|---|---|
| [__init__.py](../tests/unit/__init__.py) | Python package marker. |
| [_deps.py](../tests/unit/_deps.py) | Skip helpers for tests that read the pinned dependencies. |
| [_standins.py](../tests/unit/_standins.py) | Stand-ins for the host, shared by the lifecycle and launcher tests. |
| [test_bench.py](../tests/unit/test_bench.py) | Benchmark scaffolding: scenarios, configs, and parsing the existing checker. |
| [test_contract.py](../tests/unit/test_contract.py) | The contract: internal consistency, and no drift from its sources. |
| [test_dashboard_state.py](../tests/unit/test_dashboard_state.py) | The dashboard bridge's state (simulation/arc_dashboard/dashboard_state.py), from synthetic messages: poses, headings, plate facings, the estimate's frame conversion, trails. Pure Python: no ROS, no simulator. |
| [test_faults.py](../tests/unit/test_faults.py) | The ArcSim fault model (simulation/arc_hardware/faults.py): off by default, each setting does what it says, decisions are repeatable. |
| [test_gazebo_backend.py](../tests/unit/test_gazebo_backend.py) | Scenario -> launch translation, Docker argv, gates and checks for the Gazebo backend. |
| [test_launcher.py](../tests/unit/test_launcher.py) | The launcher (./arc, no command) and its page API, end to end, against stand-ins. |
| [test_lifecycle.py](../tests/unit/test_lifecycle.py) | ./arc up, status and down, end to end, against stand-ins. |
| [test_match.py](../tests/unit/test_match.py) | The placeholder game state (arc_sim/match.py) and the one rules file. |
| [test_metrics.py](../tests/unit/test_metrics.py) | Dashboard metrics read on the host from a run's files (arc_sim.metrics). |
| [test_migration.py](../tests/unit/test_migration.py) | The simulator packages imported from controls_odin1_nav, and arc's view of them. |
| [test_parity.py](../tests/unit/test_parity.py) | The parity matrix (contract/parity.yaml) and the report logic (arc_sim/parity.py): complete rows, honest verdicts, live checks that can confirm or fail a row but never upgrade it. |
| [test_presets.py](../tests/unit/test_presets.py) | The scenario presets: complete, runnable, and geometrically what they claim. |
| [test_repos.py](../tests/unit/test_repos.py) | The dependency manifests. |
| [test_runsummary.py](../tests/unit/test_runsummary.py) | Run summaries from a run folder (arc_sim.runsummary). |
| [test_scenario.py](../tests/unit/test_scenario.py) | Scenario validation: structure, meaning, defaults, namespaces. |
| [test_sources.py](../tests/unit/test_sources.py) | The readers for the Gazebo arena and Sentry dimensions. No simulator, no ROS. |
| [test_vmcu.py](../tests/unit/test_vmcu.py) | The ArcSim virtual MCU against the PRODUCTION chassis codec (controls_odin1_nav mcu_velocity_protocol.py at its pin): what the adapter sends, the virtual MCU executes; what the virtual MCU echoes, the adapte… |

## External and generated directories

| Folder | Contents and ownership |
|---|---|
| `deps/controls_odin1_nav/` | Pinned production launch files, cloud/mapping/Nav2/mission packages and serial adapter. External repository, read-only in Docker. |
| `deps/CV_Detection/` | Pinned production CV messages, tracker, processor, solver and gimbal bridge. External repository, read-only in Docker. |
| `workspace/build/`, `workspace/install/`, `workspace/log/`, `workspace/local/<checkout-id>/` | Native colcon build products; rebuild on each architecture, never copy x86 binaries onto AGX. |
| `runs/<run>/` | Resolved scenario, lifecycle record, backend/bridge/adapter logs, evaluation CSVs, recordings and summaries. Preserve verification evidence. |
| `runs/*autonomy-verification*/navigation/` | Periodic grids, filtered point-cloud bytes/metadata and TF; final motion/plan history. |
| `.git/` | Version history, index and repository metadata; never simulator runtime data. |
| `.pytest_cache/`, `**/__pycache__/` | Reproducible local test/Python caches, not maintained source. |

## Cleanup boundaries

The normal operator entry point is `arc`; package utilities remain available for
standalone model development. `wasd_teleop.py` has hold/latch and gimbal-pitch
behavior distinct from `drive_teleop.py`; deleting or aliasing it would change
existing workflows. Likewise, analytical aim evaluators and physical shooter
checks validate different contracts. Gazebo benchmarking remains separate from runtime. The two obsolete planned
localization/navigation files were retired; their distinct acceptance goals
remain in ROADMAP.md.

Autonomy snapshot capture avoids repeating the complete growing trajectory and
plan history in every periodic snapshot; the final snapshot retains them once.
No production checkout, working integration, model asset or verification run
is removed. The earlier four-file retirement left 357 source/support files; retiring the
uncalled video-only `demo_drive.py` leaves 356 under the same inventory scope.
Its CMake install entry and obsolete video instructions were removed together.
