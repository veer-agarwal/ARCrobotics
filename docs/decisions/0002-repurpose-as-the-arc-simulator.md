# 0002: Repurpose This Repository as the ARC Simulator

Historical decision: runtime ownership was superseded by [ADR 0003](0003-own-the-simulator-packages.md). Use the root Quickstart for current commands.


- Status: proposed
- Date: 2026-10-16
- Supersedes: [0001](0001-make-isaac-sim-a-standalone-repository.md)

## Context

The simulator must eventually run on the Jetson AGX Orin. Isaac Sim is too
heavy for that target, so it is no longer viable.

The team wants one simulator for full robot battles: one command, one world,
several robots, sensors, navigation, CV and auto-aim, referee and mission,
shooting and damage, and metrics. Backend processes may stay separate; "one
simulator" means one coordinated world, one launcher and one operator
interface.

Gazebo and ManiSkill/SAPIEN are both candidates. Neither is chosen until an
AGX benchmark exists.

The pieces already exist in other repositories: the Gazebo Sentry simulation
and auto-aim simulation in `controls_odin1_nav`, the CV stack in
`CV_Detection`, the referee and mission packages in `controls_odin1_nav`, and
a ManiSkill simulator in `TR-Simulation-ARCTIC-2026`.

## Decision

This repository owns **integration, not copies**: the simulator-to-stack
contract, scenarios, the launcher, backend adapters, checks and benchmarks.
It owns no robot, navigation, CV or referee code.

Dependencies are pinned with a vcstool manifest, `arc.repos`, at full commit
SHAs. `arc.tracking.repos` names the branch each follows. `./arc bootstrap`
fetches them into the ignored `deps/` directory with plain git, so vcstool is
not required. Pins change only through a reviewed merge request;
`./arc deps propose` prepares one.

The contract, `contract/interfaces.yaml`, sits at the real robot's hardware
boundary: `/cmd_vel` into the chassis and `aim_solution` into the gimbal
board, sensors and state out. Each backend provides a virtual chassis MCU and
a virtual gimbal board behind it. Joint-level topics are backend-private.
Contract tests read the pinned dependencies and fail on drift.

The existing Gazebo simulation is the first backend. It is wrapped, not
modified: `arc` drives `controls_odin1_nav/scripts/run-sim.sh` from the pinned
checkout and runs that repository's own checkers.

Scenarios, `scenarios/*.yaml` against `scenarios/schema.json`, describe the
world, robots, teams, spawns, sensors and mode.

Robots are namespaced by id (`red_sentry`). One robot runs without a
namespace, so names stay exactly as they are today and the existing checks
apply unchanged.

## Alternatives

- **Git submodules.** Pinned, but detached heads and per-submodule SSH auth
  trip people up, and they fit a ROS `src/` layout poorly.
- **Copy the code in.** This forks production code. It was ruled out.
- **Keep Isaac Sim.** It cannot run on the AGX.
- **Contract at the joint level** (`/swerve/*`). That is right for reusing
  Gazebo nodes inside another simulator, but it ties every backend to the
  Gazebo swerve controller. The hardware boundary is backend-neutral.

## Effects

- A fresh clone needs `./arc bootstrap` once, then `./arc up`.
- `controls_odin1_nav`, `CV_Detection` and `TR-Simulation-ARCTIC-2026` are
  read-only here. Changes they need are proposed to their owners.
- The Isaac prototype is kept on the `archive/isaac` branch, and Veer's
  `phase1-odin1-parity` branch is untouched.

## Open risks

- `arc up` against real Docker and Gazebo has only been dry-run and tested
  against stand-ins. The first real run is the acceptance test.
- Docker needs sudo on the development workstation.
- The scheduled bump-MR job needs a project access token and job-token access
  to `controls_odin1_nav` and `CV_Detection`, which is in another group. That
  is a maintainer action.
- Multi-robot needs relative topic names and a `use_sim_time` argument in the
  nav configs: production changes, not this repository's.
