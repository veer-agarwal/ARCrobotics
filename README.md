# ARC Isaac Sim

NVIDIA Isaac Sim environment for the ARC 2026 Sentry. Phase 1 is one Sentry in
the 2026 arena with the same ROS interface as the Gazebo simulation.

- [ROADMAP.md](ROADMAP.md): phases, scope, the hardware assumption
- [INTERFACES.md](INTERFACES.md): the ROS contract to reproduce
- [CONVENTIONS.md](CONVENTIONS.md): frames, units, PhysX rules

Run every command on the workstation.

## Quick start

One command, from any directory, in one terminal:

```bash
~/ARC-Robotics/isaac_sim/run.sh
```

A window opens with the arena and one Sentry driving a scripted square. Isaac
Sim takes about a minute to start. Close the window or press `Ctrl+C` to stop.

To check that everything works, also one command:

```bash
~/ARC-Robotics/isaac_sim/run.sh check
```

It runs the unit tests, the sources check and a headless simulation, and ends
with `ALL CHECKS PASSED`.

## What needs what

| To do this | You need |
|---|---|
| Run the simulation | this repository and Isaac Sim |
| Run the scripted demo drive | also `controls_odin1_nav` |
| Run the unit tests, rebuild the assets | also `controls_odin1_nav` |

`controls_odin1_nav` is expected beside this repository:

```
~/ARC-Robotics/
├── isaac_sim/            this repository
└── controls_odin1_nav/   read, never written
```

Set `ARC_CONTROLS_ROOT` if it is elsewhere. Use its `odin1-gazebo-sim`
branch: `main` does not have the 2026 arena or the Sentry model yet.

This repository does not copy the Sentry dimensions, the arena, or the swerve
kinematics. It reads them from `controls_odin1_nav` when the assets are
built, so the two simulators cannot drift apart. The built assets are
committed, which is why a run does not need the sibling.

## Prerequisites

- Isaac Sim 6.1.0 at `~/isaacsim`. Set `ISAACSIM_ROOT` for another location.
- NVIDIA driver 595.58.03 or later.

Install Isaac Sim outside every Git repository:

```bash
curl -L -o ~/Downloads/isaac-sim-standalone-6.1.0-linux-x86_64.zip \
  https://downloads.isaacsim.nvidia.com/isaac-sim-standalone-6.1.0-linux-x86_64.zip
md5sum ~/Downloads/isaac-sim-standalone-6.1.0-linux-x86_64.zip
# expect b471383a51f259e0af22541f05c34b0e
mkdir -p ~/isaacsim
unzip -q ~/Downloads/isaac-sim-standalone-6.1.0-linux-x86_64.zip -d ~/isaacsim
~/isaacsim/post_install.sh
```

## Options

```bash
./run.sh --help
```

| Option | Effect |
|---|---|
| `--headless` | no window; the camera still renders |
| `--steps N` | stop after N render steps |
| `--subset red_half` | 13 arena boxes instead of 21 |
| `--start blue` | spawn in the Blue Starting Zone |
| `--drive still` | no chassis command |
| `--pitch-deg D` | gimbal pitch hold; positive is nose down |
| `--camera-xyz X,Y,Z` | camera mount in the `pitch_link` frame |
| `--save-frame PATH` | write one camera PNG and exit |

The robot is not controlled by ROS yet. `--drive demo`, the default, replays a
fixed square through a simplified in-process controller. It is a smoke test,
not the controller: see [INTERFACES.md](INTERFACES.md) for the real command
path.

## What the check expects

- The unit tests pass. They need neither Isaac Sim nor ROS.
- `sources match the lock`: the committed assets are current.
- The Sentry settles at `z = 0.0120`, the floor top.

## Rebuild the assets

Run this after a change to `sentry_dims.xacro` or `arc_arena.sdf`:

```bash
scripts/build_assets.sh
```

It rewrites `assets/` and `sources.lock`. The assets are text `.usda` and JSON
so a diff is readable. They are generated files: change the builder or the source, not
the asset.

`scripts/check_sources.py` fails when a source changed after the assets were
built, and names the file.

## Tests

| Tier | Needs | Covers |
|---|---|---|
| `tests/unit` | Python 3, PyYAML, `controls_odin1_nav` | source readers, camera, rotation maths, contract against the Gazebo bridge table, lock file, committed assets |
| `tests/sim` | Isaac Sim | resting pose, velocity tracking, barrier contact, sensors. Not written yet |
| `tests/parity` | ROS 2 Humble | the Gazebo checkers against Isaac: `scripts/run_parity.sh` |

## Files

```
arc_isaac/
├── paths.py             finds controls_odin1_nav; lists every file read from it
├── params.py            runtime parameters, from committed JSON
├── rotation.py          fixed-axis RPY to quaternion, plain Python
├── scene.py             stage, arena, Sentry, camera
├── scene_constants.py   start poses and floor height, no Isaac import
├── sources/             readers for the arena, the dimensions, the camera and the Odin1
├── sensors/             sensor helpers that need no Isaac: the Odin1 ray grid
├── assets/              USD builders
├── control/             in-process swerve controller, for runs without ROS
└── ros/contract.py      the ROS interface as data
run.sh                   the one command
launch/                  companions.launch.py: the ROS nodes beside the simulator
scripts/                 run_sentry.py, build_assets.sh, check_sources.py, run_parity.sh
assets/                  generated USD and runtime parameters
experimental/opponent/   a scripted, sensor-free opponent; outside Phase 1
```

## Things that will surprise you

**Wheels collide as spheres.** PhysX has no cylinder collider. See
CONVENTIONS.md for the measurement.

**The camera cannot see a low target at range.** At the Gazebo mount the lens
sits 0.01 m above the shooter body, which hides everything below about 4
degrees. Use `./run.sh --camera-xyz 0.26,0,0.06` to clear it.

**The long barrier is 1.2 m ahead of the Red spawn.** Driving forward parks
the Sentry against it at `x = -4.040`. That is correct contact, not a fault.

**The Sentry has no turret yaw.** It has nine joints: four steer, four wheel,
and pitch.
