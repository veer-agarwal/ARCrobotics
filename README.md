# ArcSim

A simulator for the Sentry. It runs our real production software (navigation,
auto-aim, the MCU adapter) against a simulated robot, arena and opponent, so you
can test without hardware. Gazebo and ROS 2 run inside Docker; you control
everything from a page in your browser.

You don't need to know Gazebo, ROS or Docker to use it.

## 1. Set up once (pick your computer)

| Your computer | Do this first | Guide |
|---|---|---|
| **Linux PC with an NVIDIA GPU** (lab PC) | Docker + NVIDIA Container Toolkit; `sudo -v` in the terminal you launch from | [QUICKSTART.md](QUICKSTART.md) |
| **Jetson AGX Orin** | JetPack 6, Docker with the NVIDIA runtime | [QUICKSTART.md, Jetson section](QUICKSTART.md#jetson-agx-orin-native-arm64-setup) |
| **Mac (Apple silicon)** | Docker Desktop or Rancher Desktop, then `bash scripts/setup_macos.sh` | [docs/MACOS.md](docs/MACOS.md) |
| **Windows** | WSL2 with Ubuntu 22.04 and Docker Desktop; run everything inside WSL | [docs/WINDOWS_PLAN.md](docs/WINDOWS_PLAN.md) (full guide coming) |

Every computer also needs an SSH key on your GitLab account (`ssh -T git@gitlab.com`
should greet you by name).

Then, on any of them:

```bash
git clone git@gitlab.com:nyu-robomaster/autonomy/isaac-sim.git arc-sim
cd arc-sim
./arc bootstrap      # downloads the code it tests and builds everything (slow the first time)
```

## 2. Run it

```bash
./arc
```

Your browser opens the dashboard. Pick a scenario, pick how to run it, and press
**Start Simulation**. The status lights turn green in about a minute.

**How to run it:**

- **Visual / Interactive**: watch and drive. Gazebo and RViz windows can be opened
  from the page (on a Mac they open in Screen Sharing).
- **Headless / Testing**: no windows. Faster, and the right choice for checks or
  over SSH.

**What to run:**

| You want to... | Scenario | Robot control / runtime |
|---|---|---|
| Drive the Sentry against an opponent, with the real auto-aim | **Battle Practice** | manual (Browser WASD) |
| Watch the Sentry play on its own (behavior tree + Nav2) | **Battle Practice** | **Match Autonomy** |
| Test navigation and mapping on the production autonomy stack | **Autonomy Practice** | runtime **Practice** (lighter) or **Validation** (camera and all diagnostics) |
| Check that everything works | any running scenario | **Run Checks** in the page, or `./arc check --live` |

Developer mode (switch at the top right) also lists engineering tests: spinning,
strafing, occluded and lost targets, sensor faults.

Drive with **Browser WASD** (W/S forward/back, A/D sideways, Q/E turn, Space stops).
Stop with **Stop Simulation**, or Ctrl+C in the terminal.

## Without the dashboard

```bash
./arc up scenarios/sentry_vs_opponent.yaml --headless --detach   # start, return when ready
./arc status                                                     # what is running
./arc down                                                       # stop it
./arc check --live scenarios/check_opponent_spin.yaml            # full check: start, test, stop
./arc --help                                                     # everything else
```

Each run saves its logs and metrics in `runs/<time>-<scenario>/`.

## When something goes wrong

Look up the message in [QUICKSTART.md, "When something goes wrong"](QUICKSTART.md#when-something-goes-wrong),
or the Mac table in [docs/MACOS.md](docs/MACOS.md#when-something-goes-wrong).

## Good to know

- **What is real and what is simulated:** the CV tracker, processor and aim
  solver, Nav2 and the MCU adapter are the production code, unchanged. The robot,
  sensors, arena and opponent are simulated. Detections come from simulator truth,
  not camera images. HP, ammo and heat are values you set by hand, not a referee.
  Details: [CURRENT_STATUS.md](CURRENT_STATUS.md).
- **Speed:** a lab PC with a GPU runs in real time. A Mac has no GPU in Docker, so
  sensor-heavy scenarios run slower than real time; results stay correct, just slower.
- **Testing your own Controls changes:** pick **Local Development** in the page to
  build your Controls checkout, uncommitted edits included. See
  [QUICKSTART.md](QUICKSTART.md#test-an-existing-controls-checkout).

## For developers

To check the mapping floor tolerance (7.5 cm, from Controls' `shanghai_sentry.yaml`) in a dedicated stationary simulation, run
`./arc check --mapping`. It builds the edited Controls checkout in Local Development
mode, tests 6 cm and 9 cm fixtures, saves the 3D OctoMap and flattened Nav2 map,
and opens RViz with both displays. The 7.5 cm fixture is diagnostic; the exact
inclusive boundary is covered by the Controls C++ test. Navigation control stays
off. Inspect the maps under the printed run directory, then use `./arc down`.
For automated runs, `./arc check --mapping --headless` saves and stops the instance.
An existing simulator must be stopped first. This requires a built ArcSim image,
Docker access, and a desktop display for RViz. The first Local Development build
can take several minutes.

| Area | Purpose |
|---|---|
| `arc`, `arc_sim/` | CLI, dashboard, scenario validation and lifecycle |
| `simulation/sentry_sim/` | Robot, worlds, sensors, motor layer, autonomy composition, optional shooter |
| `simulation/sentry_autoaim_sim/` | Opponent, ideal detections, virtual gimbal, aim evaluation, controller |
| `simulation/arc_hardware/`, `arc_dashboard/`, `arc_checks/` | Virtual serial hardware, dashboard ROS bridge, acceptance checks |
| `scenarios/`, `rules/`, `contract/` | Run configuration, placeholder rule data, interface definitions |
| `docker/` | The image, plus per-host overlays (NVIDIA, WSL, macOS) |
| `tests/`, `bench/` | Host checks and AGX performance qualification |
| `arc.repos`, `deps/` | Pinned production repositories (`deps/` is ignored) |
| `workspace/`, `runs/` | Build products and run evidence (ignored) |

Production Controls and CV code stays in its own repositories; ArcSim builds and
runs it from the pins in `arc.repos`.

References: [architecture](docs/ARCHITECTURE.md), [dashboard](docs/DASHBOARD.md),
[scenarios](docs/SCENARIOS.md), [XML strategy](docs/XML_STRATEGY.md),
[autonomy runtime](docs/AUTONOMY_RUNTIME.md), [parity](docs/PARITY.md),
[contract](contract/CONTRACT.md), [conventions](docs/CONVENTIONS.md),
[lab performance](docs/LAB_PERFORMANCE_AUDIT.md), [roadmap](ROADMAP.md),
[benchmark](docs/BENCHMARK.md), [agent handoff](AGENT_CONTEXT.md).
