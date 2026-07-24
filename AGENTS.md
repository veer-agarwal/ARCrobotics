# Agent Guide

This file is the required starting point for coding agents working in this
repository. Read it before inspecting or changing project files.

## Project purpose

This repository contains the ROS 2 environment and infrastructure for
localization, mapping, and eventually Nav2 on an NVIDIA Jetson Orin Nano using
a Manifold Tech Odin1 Spatial Memory Module.

The project is also a learning environment. Developer understanding and
ownership are requirements, not optional documentation work.

## Read order

Before making a change:

1. Read [`README.md`](README.md) for the current milestone.
2. Read [`docs/agents/PROJECT_CONTEXT.md`](docs/agents/PROJECT_CONTEXT.md) for
   hardware facts, scope, and open questions.
3. Read the relevant records in [`docs/decisions`](docs/decisions).
4. Read
   [`docs/agents/WORKING_AGREEMENTS.md`](docs/agents/WORKING_AGREEMENTS.md).
5. Inspect `git status` and preserve existing staged, unstaged, and untracked
   developer work.
6. Inspect only the portion of the codebase relevant to the requested task.

If documentation and implementation disagree, do not silently choose one.
Point out the mismatch and establish which is current.

## Mandatory collaboration rules

- Default to explanation, review, and suggested commands. Change files or
  system state only when the developer explicitly requests implementation.
- Explain the purpose and important tradeoffs of infrastructure and ROS
  choices. Do not turn a learning request into an unexplained finished system.
- Ask for a developer decision when the choice materially changes
  architecture, hardware behavior, security, or maintainability.
- Make reasonable, clearly stated assumptions for small reversible details.
- Never claim hardware behavior has been verified unless it was tested on the
  relevant hardware and the result was observed.
- Report what changed, what was verified, and what remains uncertain.

## Safety and system boundaries

Unless explicitly requested, do not:

- install or remove host packages;
- change Docker daemon, NVIDIA runtime, networking, group, or udev settings;
- access or reconfigure connected sensors;
- command motors, chassis motion, or turret motion;
- build, start, stop, or remove containers;
- commit, push, rebase, force-push, or rewrite Git history; or
- delete developer data, build artifacts, maps, recordings, or containers.

Treat physical actuation as safety-critical. Require an explicit request and
confirm that an emergency-stop method, safe test area, and conservative limits
exist before commanding real hardware.

## Established architecture

- Target computer: NVIDIA Jetson Orin Nano Developer Kit, ARM64.
- Primary sensor: Manifold Tech Odin1 Spatial Memory Module.
- Odin1 is the only planned localization and mapping sensor.
- Wheel encoder odometry is not planned.
- The yawing, non-pitching turret is the navigation body frame.
- The chassis may rotate continuously beneath the turret.
- Initial milestone: handheld Odin1 mapping, map saving, and relocalization.
- Physical drive integration and Nav2 motion are later milestones.

Do not reverse an accepted architecture decision without adding a superseding
record in `docs/decisions`.

## Repository conventions

- Put container definitions in `docker/`.
- Put ROS 2 packages under a workspace `src/` directory when that workspace is
  introduced.
- Do not commit generated ROS/colcon directories such as `build/`, `install/`,
  or `log/`.
- Do not commit bags, maps, point clouds, calibration data, credentials, device
  serial numbers, or other large/sensitive runtime artifacts unless the
  developer deliberately approves an appropriate storage policy.
- Prefer small, reviewable changes over broad scaffolding.
- Use clear names and comments that explain constraints, not syntax.
- Keep host-specific values configurable rather than embedding them in images.
- Keep third-party source separate from project-owned packages and record its
  version or commit.

## Documentation maintenance

- Update `README.md` when the current milestone or usable entry points change.
- Update `docs/agents/PROJECT_CONTEXT.md` when durable project facts change.
- Add an architecture decision record for decisions with meaningful long-term
  tradeoffs. Do not edit old accepted decisions to conceal a change in course.
- Keep commands copyable and state whether they run on the host or inside a
  container.
- Mark proposals as proposed; do not document them as implemented.

## Verification

Use verification proportional to the change. At minimum for file changes:

```bash
git diff --check
git status --short
```

When applicable, also validate Docker syntax/builds, ROS dependencies,
`colcon` builds and tests, launch files, topic names, and the TF tree. If a
check cannot be run, state that plainly rather than treating it as passed.

