# ArcSim

One dashboard, one Gazebo world and one simulation clock for testing the Sentry's
production software against simulated hardware. ROS 2 Humble and Gazebo Harmonic
run in Docker; the host runs the launcher and browser dashboard.

**Start with [QUICKSTART.md](QUICKSTART.md)** for installation, AGX setup and controls.

For slow lab-PC runs, GPU setup, and HP-driven Match Autonomy debugging, see
the [lab performance audit](docs/LAB_PERFORMANCE_AUDIT.md).
For agent handoff, read [AGENT_CONTEXT.md](AGENT_CONTEXT.md).

```bash
./arc bootstrap      # fetch pinned dependencies and build
./arc                # open the existing dashboard
```

Keep Docker sudo-only. If authentication is needed, use `sudo -v` in the terminal
that launches ArcSim. No Docker-group membership or socket permission changes are needed.

## What you can do

- Run **Match Autonomy** with an [XML behavior tree](docs/XML_STRATEGY.md):
  patrol, scan, retreat on low HP/overheat, and stop on invalid state. Edit
  strategy priorities and parameters in XML; Nav2 executes the navigation.
- Drive in **Sentry vs opponent** with Browser WASD, terminal controls or a browser
  gamepad; track the opponent through the production aim stack and serial bridge.
- Watch the tactical map, robot POV and Gazebo view; record runs and reset poses.
- Run **Jetson autonomy**: production cloud processing, occupancy mapping, Nav2
  and the MCU chassis adapter, with explicitly emulated Odin pose output.
  Send numeric goals or enable **Click map to navigate** in Practice controls.
  Choose **Autonomy Practice** to omit optional camera, mission and wheel diagnostics,
  or **Engineering validation** for the full runtime. Production navigation and
  safety processing stay enabled in both; see the [runtime audit](docs/AUTONOMY_RUNTIME.md).
- Build the optional attributed RMOSS shooter for manual physical projectiles and
  identified armor/body/wall contacts. Analytical `/aim/hit` remains a separate metric.
- Select **Stable** pinned sources or **Local Development** for an existing Controls
  checkout. Local mode includes uncommitted edits, mounts source read-only and builds
  in an isolated workspace; it never changes the production branch.

Implemented does not mean fully accepted: see [CURRENT_STATUS.md](CURRENT_STATUS.md)
for live evidence and remaining checks. Physical Odin SLAM, real camera-based CV,
AGX qualification and referee-controlled matches remain outstanding. HP/ammo/heat
and match controls are placeholders, not firing authorization.

To check the 6 cm mapping threshold in a dedicated stationary simulation, run
`./arc check --mapping`. It builds the edited Controls checkout in Local Development
mode, tests 5 cm and 7 cm fixtures, saves the 3D OctoMap and flattened Nav2 map,
and opens RViz with both displays. The 6 cm fixture is diagnostic; the exact
inclusive boundary is covered by the Controls C++ test. Navigation control stays
off. Inspect the maps under the printed run directory, then use `./arc down`.
For automated runs, `./arc check --mapping --headless` saves and stops the instance.
An existing simulator must be stopped first. This requires a built ArcSim image,
Docker access, and a desktop display for RViz. The first Local Development build
can take several minutes.

## Repository ownership

| Area | Purpose |
|---|---|
| `arc`, `arc_sim/` | CLI, existing dashboard, scenario validation and lifecycle |
| `simulation/sentry_sim/` | Robot, worlds, sensors, motor layer, autonomy composition and optional shooter |
| `simulation/sentry_autoaim_sim/` | Opponent, ideal detections, virtual gimbal, aim evaluation and controller |
| `simulation/arc_hardware/`, `arc_dashboard/`, `arc_checks/` | Virtual serial hardware, dashboard ROS bridge and acceptance checks |
| `scenarios/`, `rules/`, `contract/` | Run configuration, placeholder rule data and interface definitions |
| `docker/` | Humble/Harmonic build and runtime environment |
| `tests/`, `bench/` | Host checks and AGX performance qualification |
| `arc.repos`, `deps/` | Dependency pins and ignored external checkouts |
| `workspace/`, `runs/` | Ignored build products and run evidence |

Production Controls and CV stay in their owning repositories. ArcSim builds/runs
those components rather than maintaining duplicate controllers. The original
Controls simulator remains the fallback; see [MIGRATION.md](docs/MIGRATION.md).

## Team references

- [Quickstart](QUICKSTART.md): setup, driving, navigation, Local Development and AGX.
- [Current status](CURRENT_STATUS.md): what is implemented and actually verified.
- [Architecture](docs/ARCHITECTURE.md): execution paths and folder/file inventory.
- [Dashboard](docs/DASHBOARD.md) and [scenarios](docs/SCENARIOS.md): operator behavior.
- [Parity](docs/PARITY.md), [contract](contract/CONTRACT.md) and
  [conventions](docs/CONVENTIONS.md): interfaces, frames and limitations.
- [Roadmap](ROADMAP.md): remaining engineering milestones.
- [Benchmark](docs/BENCHMARK.md): AGX measurement procedure.

Useful CLI commands: `./arc --help`, `./arc check`, `./arc check --autonomy`,
`./arc check --hardware`, `./arc status`, `./arc down`. Live verification commands
build, start, save evidence and stop as one operation; don't substitute a passing
startup gate for an acceptance result.
