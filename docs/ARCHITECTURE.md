# Architecture

## The principle

This repository owns integration, not copies. Every robot, CV, navigation and
referee component stays in the repository that owns it. This one pins those
repositories, composes them into one world, and checks the result. That is
what lets the whole team maintain it: each team keeps its own code, and the
simulator only depends on its interfaces.

## Layers

```
operator ── ./arc ── scenario.yaml
                │
                ├─ backend adapter (arc_sim/backends/<name>.py)
                │     └─ simulator: Gazebo today, ManiSkill under evaluation
                │          └─ virtual robot: virtual chassis MCU, virtual gimbal
                │             board, sensors, clock, ground truth
                │
                ├──────── contract (contract/interfaces.yaml) ────────
                │
                └─ robot stack, unchanged: Nav2, CV, referee, mission
```

The **contract** is the only thing the two sides share. It sits where the real
robot's hardware boundary sits:

- the chassis takes `/cmd_vel`, as the MCU adapter does on the real robot;
- the gimbal takes `aim_solution` and reports `gimbal/attitude`, as
  `stm32_serial_bridge` does on the real robot;
- sensors (Odin1 cloud and IMU, cameras), state (`/clock`, joint states, TF)
  and ground truth come out.

Anything behind the virtual boards is private to a backend: Gazebo's
`/swerve/*` joint topics, for example. A new backend has to provide the
contract and nothing else.

## Dependencies

| File | Says |
|---|---|
| `arc.repos` | the exact commit of each dependency; what everyone runs |
| `arc.tracking.repos` | the branch each dependency follows |

`./arc bootstrap` checks the pins out under `deps/`, using plain git, so it
works without vcstool. Both files are vcstool format, so `vcs import` works
too.

Pins never move silently. `./arc deps propose --write` writes the newer branch
heads into `arc.repos` for review in a merge request; the merge request's
pipeline runs the contract tests against the new pins. A scheduled GitLab job
can run the same command; it needs a project access token and job-token access
to `controls_odin1_nav` and `CV_Detection`, which a maintainer must grant.

The contract tests read the pinned dependency files, for example
`gazebo_bridge.yaml`, `smoke_check.py`, `fake_referee.py` and the CV node
sources. When a dependency renames a topic or changes a type or rate, they
fail and name it.

## Launch and shutdown

`./arc up` validates the scenario, asks the backend whether it can run it, and
creates `runs/<time>-<scenario>/`. It starts the backend on a pseudo-terminal
in its own process group, then waits on **readiness gates**, in order:

1. the container is up;
2. `/clock` advances;
3. every topic the scenario needs is advertised;
4. odometry and LiDAR messages actually arrive.

Each gate has a timeout. A failed gate prints the last log lines and stops
everything it started.

Shutdown is the same from `Ctrl+C`, `./arc down` or a failed gate: stop the
container, then signal the process group, then record the run as stopped.

## Scenarios

A scenario names the backend, the world, the mode, and each robot's id, team,
spawn, control, sensors and stack. `scenarios/schema.json` defines the
structure. `arc_sim/scenario.py` adds the rules a schema cannot express:
unique ids, an id that starts with its team, named spawns that exist, and
sensor-free scripted robots. Each backend then reports what it cannot run yet,
and `arc` refuses those scenarios with that reason rather than half-running
them.

## Namespaces

Robot id `<team>_<type>[_<n>]` is the namespace. Per-robot topics become
`/<robot_id>/<name>`. There is one global `/tf`, with frames prefixed
`<robot_id>/`. `/clock`, `map`, `world` and the referee are shared. A
one-robot scenario uses no namespace, so every name is exactly as today and
the existing checks need no change.

Several robots need production changes first, and those belong to the owning
teams: the nav configs use absolute topic names, which a namespace does not
move, and they hard-code `use_sim_time: false`.

## Ground truth first

Each stage is validated against simulator truth before the real component
replaces it:

| Stage | Truth-fed | Real |
|---|---|---|
| Odometry | `/robot/odometry` (today) | Odin localization |
| Detector | ground-truth detector from `/sim/armor_truth` | the production detector on a simulated image |
| Referee | fixed values | live referee |

Scenarios choose which, per robot (`stack.detector`, for example). Truth
topics are marked `role: truth` in the contract.

## Known gaps, owned elsewhere

- The production detector reads Basler or RealSense hardware directly. It
  needs a ROS image input before it can read simulated frames.
- The x86 TensorRT path may need updating for newer TensorRT APIs.
- The production model does not output a full 3-D pose.
- Nav configs hard-code `use_sim_time: false` and absolute topic names.
- Simulated odometry is ground truth, not the Odin localization interface.
- No simulator has projectiles, hits, damage, heat, ammo or a live referee yet.
