# Agent Guide

All coding agents must read this file first.

## Project purpose

This project provides ROS 2 mapping and localization for these devices:

- NVIDIA Jetson Orin Nano
- Manifold Tech Odin1 Spatial Memory Module

The project will use Nav2 later. It is also a training project. Developers
must understand and control all important decisions.

## Read order

Before you change a file, do these steps:

1. Read [README.md](README.md).
2. Read [PROJECT_CONTEXT.md](docs/agents/PROJECT_CONTEXT.md).
3. Read the applicable [decision records](docs/decisions).
4. Read [WORKING_AGREEMENTS.md](docs/agents/WORKING_AGREEMENTS.md).
5. Run `git status --short`.
6. Inspect only the files that apply to the task.

Tell the developer if the documents and the code disagree. Do not select one
source without an explanation.

## Work with the developer

- Explain important ROS and infrastructure choices.
- Give instructions by default.
- Change files or system state only after a clear implementation request.
- Ask for a decision if it changes architecture, hardware behavior, security,
  or maintenance cost.
- Make small and reversible assumptions when necessary. State each assumption.
- Do not report a hardware test as successful unless you observed the result.
- Report changes, test results, and unknown conditions.

## Safety limits

Do not do these actions without a clear request:

- Install or remove host packages.
- Change Docker, NVIDIA, network, group, or udev settings.
- Open or configure a connected sensor.
- Command the chassis, turret, or motors.
- Build, start, stop, or remove a container.
- Commit, push, rebase, force-push, or change Git history.
- Delete code, maps, logs, recordings, firmware, or containers.

Robot movement is safety-critical. Before movement, confirm these conditions:

1. The developer requested movement.
2. An emergency stop is ready.
3. The test area is safe.
4. The speed limits are low.

## Accepted architecture

- The target computer is an ARM64 Jetson Orin Nano Developer Kit.
- The Odin1 is the only planned mapping and localization sensor.
- The design does not use wheel encoder odometry.
- The yaw-only turret is the navigation body frame.
- The chassis can rotate below the turret.
- The current milestone uses a handheld Odin1 rig.
- Nav2 motion and chassis control are future work.

Do not change an accepted decision in place. Add a new decision record that
supersedes the old record.

## Repository rules

- Put container files in `docker/`.
- Put ROS 2 packages in the workspace `src/` directory.
- Do not commit `build/`, `install/`, or `log/` directories.
- Do not commit maps, bags, point clouds, calibration, credentials, firmware,
  serial numbers, or other private runtime data.
- Keep host values configurable. Do not put them in the image.
- Keep third-party source separate from project source.
- Record each third-party version or commit.
- Make small changes that are easy to review.
- Use comments to explain constraints. Do not explain simple syntax.

## Documentation rules

- Update `README.md` when an entry point or milestone changes.
- Update `PROJECT_CONTEXT.md` when a durable fact changes.
- Add a decision record for a long-term design choice.
- Keep accepted decision records as history.
- State where each command runs.
- Mark a proposal as a proposal.
- Use short sentences and active voice.
- Put one action in each instruction step.
- Use one term for each concept.
- Remove words that do not add technical meaning.
- Apply ASD-STE100 principles when they improve clarity. Do not claim formal
  compliance without a controlled-dictionary review.

## Minimum checks

After a file change, run:

```bash
git diff --check
git status --short
```

Use more checks when they apply. Examples include Docker validation, ROS
dependency checks, `colcon` builds, tests, launch checks, topic checks, and TF
checks. If you cannot run a check, state that fact.
