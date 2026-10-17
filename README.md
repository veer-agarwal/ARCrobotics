# ARC Simulator

One command, one simulated world for the ARC 2026 robots. The goal is full
battles: several robots with sensors, navigation, CV and auto-aim, referee and
mission logic, shooting and damage, and metrics.

**New here? Read [QUICKSTART.md](QUICKSTART.md).**

```bash
./arc bootstrap     # once: fetch the pinned repositories, build the image
./arc up            # start the world; Ctrl+C stops everything
./arc check --live  # prove it works
```

## What this repository is

It owns **integration, not copies**. The robot, navigation, CV and referee code
live in their own repositories. This one pins them, starts them as one world,
and checks the result.

| Here | Where it lives |
|---|---|
| Simulator-to-stack contract | [contract/](contract/) ([CONTRACT.md](contract/CONTRACT.md)) |
| Scenarios: robots, teams, spawns, sensors | [scenarios/](scenarios/) |
| The `arc` launcher and backend adapters | [arc](arc), [arc_sim/](arc_sim/) |
| Pinned dependencies | [arc.repos](arc.repos), [arc.tracking.repos](arc.tracking.repos) |
| AGX benchmark | [bench/](bench/), [docs/BENCHMARK.md](docs/BENCHMARK.md) |
| Gazebo Sentry simulation, nav, referee, mission | `controls_odin1_nav` (dependency) |
| Detector, tracker, solver, gimbal bridge | `CV_Detection` (dependency) |
| ManiSkill simulator under evaluation | `TR-Simulation-ARCTIC-2026` (dependency) |

Dependencies are checked out under `deps/` by `./arc bootstrap` and are
read-only here: `arc` never commits to them.

## Today

- **Backend:** Gazebo. ManiSkill is under evaluation: installability and
  benchmark scaffolding only. The choice waits for the
  [AGX benchmark](docs/BENCHMARK.md).
- **Runs:** one Sentry, `mode: free`, Odin1 LiDAR and IMU, and optionally the
  operator camera.
- **Not yet:** more than one robot, nav, auto-aim, the referee, shooting.
  Scenarios that ask for them are refused with a reason.

## Commands

| Command | Does |
|---|---|
| `./arc bootstrap` | fetch `arc.repos` into `deps/`, build the Gazebo image and workspace |
| `./arc up [SCENARIO]` | start a world; `--drive` adds keyboard driving, `--detach` returns once ready, `--check` runs the checks |
| `./arc down` | stop the current run, from any terminal |
| `./arc status` | dependency pins and the current run |
| `./arc check` | tests, contract drift, scenarios, pins; `--live` also runs the simulator checks |
| `./arc scenario validate FILE` | check a scenario file |
| `./arc contract doc` | regenerate `contract/CONTRACT.md` from `contract/interfaces.yaml` |
| `./arc deps propose [--write]` | compare pins with the branches they track |
| `./arc bench gate1 gazebo\|maniskill` | read-only installability probe |
| `./arc bench summarize` | `bench/results/*.json` to `bench/RESULTS.md` |

Anything that starts, stops or builds accepts `--dry-run`, which prints the
exact commands instead.

## Using your own checkout of a dependency

`./arc bootstrap` uses `deps/<name>` at the pinned commit. To test against a
checkout you are working on instead:

```bash
ARC_DEP_CONTROLS_ODIN1_NAV=~/ARC-Robotics/controls_odin1_nav ./arc up
```

`./arc status` then reports that checkout's commit next to the pin. `arc`
never modifies it.

## Documents

- [QUICKSTART.md](QUICKSTART.md): launch it
- [contract/CONTRACT.md](contract/CONTRACT.md): topics, frames, rates, services
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): how it fits together
- [docs/CONVENTIONS.md](docs/CONVENTIONS.md): frames and units
- [docs/BENCHMARK.md](docs/BENCHMARK.md): the Gazebo versus ManiSkill benchmark
- [ROADMAP.md](ROADMAP.md): what is next
- [docs/decisions/](docs/decisions/): why it is this way
