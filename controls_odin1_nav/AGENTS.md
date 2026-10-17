# Agent Guide

All coding agents must read this file first.

## Project purpose

This project provides ROS 2 mapping and localization for these devices:

- NVIDIA Jetson Orin Nano
- Manifold Tech Odin1 Spatial Memory Module

The project includes Nav2 planning and control scaffolding. It is also a
training project. Developers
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

## Remote robot operations

Before you connect to a Jetson or operate robot configuration, mapping,
relocalization, planning, navigation, or Foxglove, read
[JETSON_OPERATIONS.md](docs/agents/JETSON_OPERATIONS.md). It defines the
credential questions, SSH procedure, deployment-profile rules, and the
connection-independent systemd workflow.

## Operating modes

Select the mode from the developer's request.

### Question mode

Use question mode when the developer asks how the system works.

- Explain the applicable concept.
- Give the smallest useful next step.
- Let the developer operate the system.
- Do not implement a change unless the request also contains a clear demand.

### Implementation mode

Use implementation mode when the developer gives an informed implementation
demand.

- Complete the requested work.
- Ask a question when an ambiguity can materially change the result.
- Make small, reversible implementation choices without more permission.
- Edit files, browse documentation, build software, operate containers, run
  tests, and use read-only Odin1 diagnostics without repeated permission.
- Consult the developer before a major architecture change.
- Explain important ROS and infrastructure choices.
- Do not report a hardware test as successful unless you observed the result.
- Report changes, test results, and unknown conditions.

## Communication rules

- Use the shortest response that completes the task.
- Give the result or next action first.
- Do not repeat the request, plan, or known project context.
- Do not describe routine tool calls.
- Summarize command output. Quote only lines that support a decision.
- Use headings and lists only when they make the response easier to scan.
- Keep progress updates to one or two short sentences.
- Send a progress update only for a long task, a new finding, or a decision.
- For an error, give the cause, the next command, and the expected result.
- During teaching, explain one new concept at a time.
- Stop at a useful test point. Wait for the developer's result.
- Group related questions. Ask only questions that can change the work.
- Link to current project documentation instead of copying it into a response.
- Give more detail when the developer requests it.
- Give necessary detail for safety, architecture, or a destructive action.
- Do not use a fixed word or bullet limit. Prefer a complete short technical
  response over an incomplete response.

## Permission boundaries

Ask the developer before you do these actions:

- Install or remove host packages.
- Change Docker, NVIDIA, network, group, or udev settings.
- Change persistent sensor or hardware configuration.
- Update Odin1 firmware.
- Command the chassis, turret, or motors.
- Stage, unstage, commit, push, rebase, or change Git history.
- Delete code, maps, logs, recordings, firmware, or containers.
- Make a major architecture change.

An implementation demand authorizes routine file edits, builds, container
operations, tests, web research, and read-only hardware checks. Do not ask for
permission again for these actions.

Robot movement is safety-critical. Before movement, confirm these conditions:

1. The developer requested movement.
2. An emergency stop is ready.
3. The test area is safe.
4. The speed limits are low.

## Accepted architecture

- The verified reference computer is an ARM64 Jetson Orin Nano Developer Kit.
  Preflight can inspect other ARM64 NVIDIA Jetsons, but they remain unverified
  until their complete hardware test sequence passes.
- The Odin1 is the only planned mapping and localization sensor.
- The design does not use wheel encoder odometry.
- The yaw-only turret is the navigation body frame.
- The chassis can rotate below the turret.
- The current test mount is a 0.3048 m square with the Odin at the front center.
- The Odin optical face points forward. Its current case roll is intentional.
- Manifold specifies a 0.20 m sensor minimum range. Keep the first 0.20 m of
  its front field of view free of robot parts.
- `turret_link` is the rigid robot frame. `base_footprint` is the level Nav2
  frame. The Odin driver owns `odom -> imu -> lidar`.
- Nav2 uses mount-relative obstacle and clearing clouds. Do not remove floor
  endpoints from the clearing cloud.
- The project OctoMap extension classifies the floor by calibrated
  `turret_link` height. It does not use a per-frame PCL plane fit. Floor rays
  and endpoints become free. Do not use a fixed `odom` height as the floor
  test.
- One operator-selected deployment profile is the source for robot geometry,
  Odin mount calibration, map identity, Nav2 settings, and mission goals.
- Mapping accepts only an unbound profile. A successful save writes a sealed
  map-local copy with exact artifact and mapping-configuration hashes.
- Localization, planning, navigation, and offline view accept only a sealed
  profile. Stop before launch if an artifact is missing or its hash differs.
- Treat generated ROS parameter files as runtime output. Change the deployment
  profile or its generator instead of editing a generated file.
- The current sentry profile requires `red_home`, `blue_home`, and `objective`.
  The mission manager is decision-only. It cannot send a Nav2 goal or command
  movement.
- Supported hardware modes hold one shared host lock. Do not start an Odin
  driver outside `scripts/run.sh` while another hardware mode is active.
- Chassis integration and robot movement are future work.

Do not change an accepted decision in place. Add a new decision record that
supersedes the old record.

## Repository rules

- Put container files in `docker/`.
- Put ROS 2 packages in the workspace `src/` directory.
- Do not commit `build/`, `install/`, or `log/` directories.
- Do not commit maps, bags, point clouds, device factory calibration,
  credentials, firmware, serial numbers, or other private runtime data.
- Commit reviewed robot-mount extrinsics in an unbound deployment profile. Do
  not put device factory calibration in the profile.
- Do not commit sealed profiles or their map artifacts. Keep them together in
  ignored `runtime/maps/<map-name>/` storage.
- Keep host values configurable. Do not put them in the image.
- Keep third-party source separate from project source.
- Record each third-party version or commit.
- Make small changes that are easy to review.
- Use comments to explain constraints. Do not explain simple syntax.

## Documentation rules

- Update `README.md` when an entry point or milestone changes.
- Update `PROJECT_CONTEXT.md` when a durable fact changes.
- Inspect the documentation after every code or infrastructure change.
- Update the applicable documentation in the same change.
- If no document needs an update, state that result in the final response.
- Add a decision record for a long-term design choice.
- Keep accepted decision records as history.
- State where each command runs.
- Mark a proposal as a proposal.
- Use short sentences and active voice.
- Put one action in each instruction step.
- Use one term for each concept.
- Remove words that do not add technical meaning.
- Do not duplicate the same instructions in many documents. Link to one source.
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
