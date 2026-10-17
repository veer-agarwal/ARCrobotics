# Roadmap

The end state: one command, one world, several robots, sensors, navigation,
CV and auto-aim, referee and mission, shooting, hits and damage, and metrics.
Backend processes may stay separate; "one simulator" means one coordinated
world, one launcher and one operator interface.

The backend, Gazebo or ManiSkill/SAPIEN, is chosen by the
[AGX benchmark](docs/BENCHMARK.md), not before.

## Now: the integration layer

| Item | State |
|---|---|
| Repository layout, `./arc` launcher | done |
| `arc.repos` and `arc.tracking.repos`; `./arc bootstrap` | done; bootstrap tested against GitLab |
| Simulator-to-stack contract, with drift tests against the pinned repos | done |
| Scenario schema; `sentry_solo`, `sentry_solo_headless` | done |
| `./arc up`, `down`, `status`, `check` on the Gazebo backend | done; tested against stand-ins and dry-run; **first real run pending** |
| Namespace convention | defined; one-robot mode only |
| Benchmark scaffolding: gate-1 probes, configs A to D, run harness | done; **not yet run on the AGX** |
| Quick Start | done; **needs a cold run by someone who did not write it** |

## Next

1. A real `./arc check --live` on a workstation with Docker access, then on the AGX.
2. Benchmark gate 1 for both backends on the AGX.
3. A scripted `/cmd_vel` drive trace for repeatable runs and benchmarks.
4. A scheduled CI job that runs `./arc deps propose --write` and opens an MR.
   Needs a maintainer to grant the token and cross-project access.
5. Wire in the auto-aim simulation as a stack option.
6. Wire in Nav2 and the referee as stack options.

## Later, in order

- Multi-robot worlds; scripted opponents stay sensor-free.
- Projectiles, hit detection, damage, heat, ammo.
- Live referee; battle reset, start and stop.
- Synthetic data; Jetson and hardware-in-the-loop.

## Changes needed in other repositories

These belong to their owning teams. This repository proposes them; it does not make them.

| Change | Repository | Needed for |
|---|---|---|
| Relative topic names; `use_sim_time` as a launch argument | `controls_odin1_nav` (nav configs) | multi-robot, Nav2 in simulation |
| A ROS image input for the detector | `CV_Detection` | the real detector on simulated frames |
| Newer TensorRT APIs on x86 | `CV_Detection` | the detector on development machines |
| Full 3-D pose output | `CV_Detection` | ground-truth comparison of the real detector |
| A simulated localization path, or Odin localization in the loop | `controls_odin1_nav` | moving odometry off ground truth |
