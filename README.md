# ARC Isaac Sim

NVIDIA Isaac Sim environment for the ARC 2026 Sentry. Phase 1 is one Sentry in
the 2026 arena with the same ROS interface as the Gazebo simulation.

- [ROADMAP.md](ROADMAP.md): phases, scope, the hardware assumption
- [INTERFACES.md](INTERFACES.md): the ROS contract to reproduce
- [CONVENTIONS.md](CONVENTIONS.md): frames, units, PhysX rules

Run every command on the workstation, from the repository root.

## Layout on disk

```
~/ARC-Robotics/
├── isaac_sim/            this repository
└── controls_odin1_nav/   read, never written
```

This repository does not copy the Sentry dimensions, the arena, or the swerve
kinematics. It reads them from `controls_odin1_nav`, so the two simulators
cannot drift apart. Set `ARC_CONTROLS_ROOT` if that checkout is elsewhere.

The generated assets under `assets/` are committed, so the simulation loads
without the sibling. Rebuilding them needs it.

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

## Run

```bash
~/isaacsim/python.sh scripts/run_sentry.py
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

The ROS interface is not wired up yet. Until it is, `--drive demo` moves the
chassis with an in-process swerve controller.

## Check

```bash
python3 -m unittest discover -s tests/unit -t .
python3 scripts/check_sources.py
~/isaacsim/python.sh scripts/run_sentry.py --headless --steps 800
```

Expected results:

- The unit tests pass. They need neither Isaac Sim nor ROS.
- `check_sources.py` prints `sources match the lock`.
- The Sentry settles at `z = 0.0120`, holds that height while it drives, and
  returns near its spawn.

## Rebuild the assets

Run this after a change to `sentry_dims.xacro` or `arc_arena.sdf`:

```bash
scripts/build_assets.sh
```

It rewrites `assets/` and `sources.lock`. The assets are text `.usda` so a diff
is readable. They are generated files: change the builder or the source, not
the asset.

`scripts/check_sources.py` fails when a source changed after the assets were
built, and names the file.

## Tests

| Tier | Needs | Covers |
|---|---|---|
| `tests/unit` | Python 3 | source readers, rotation maths, contract against the Gazebo bridge table, lock file, committed assets |
| `tests/sim` | Isaac Sim | resting pose, velocity tracking, barrier contact, sensors. Not written yet |
| `tests/parity` | ROS 2 Humble | the Gazebo checkers against Isaac. Not written yet |

## Files

```
arc_isaac/
├── paths.py             finds controls_odin1_nav; lists every file read from it
├── rotation.py          fixed-axis RPY to quaternion, plain Python
├── scene.py             stage, arena, Sentry, camera
├── scene_constants.py   start poses and floor height, no Isaac import
├── sources/             readers for arc_arena.sdf and sentry_dims.xacro
├── assets/              USD builders
├── control/             in-process swerve controller, for runs without ROS
└── ros/contract.py      the ROS interface as data
scripts/                 run_sentry.py, build_assets.sh, check_sources.py
assets/                  generated USD
experimental/opponent/   a scripted, sensor-free opponent; outside Phase 1
```

## Things that will surprise you

**Wheels collide as spheres.** PhysX has no cylinder collider. See
CONVENTIONS.md for the measurement.

**The camera cannot see a low target at range.** At the Gazebo mount the lens
sits 0.01 m above the shooter body, which hides everything below about 4
degrees. Use `--camera-xyz 0.26,0,0.06` to clear it.

**The long barrier is 1.2 m ahead of the Red spawn.** Driving forward parks
the Sentry against it at `x = -4.040`. That is correct contact, not a fault.

**The Sentry has no turret yaw.** It has nine joints: four steer, four wheel,
and pitch.
