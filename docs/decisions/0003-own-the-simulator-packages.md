# 0003: Own the Simulator Packages

- Status: proposed
- Date: 2026-10-20
- Amends: [0002](0002-repurpose-as-the-arc-simulator.md) ("integration, not copies")

## Context

0002 kept every simulator package in `controls_odin1_nav` and made this
repository wrap it. In practice that meant:

- A teammate needed the right controls feature branch, CV next to it, and
  two or three terminals with the right shell scripts.
- The simulator lived in the nav repository, with its CI, its review and its
  branch, though none of it runs on the robot.
- `arc` drove `run-sim.sh` from outside and could not change what it did.

`controls_odin1_nav@e496d03` (`combined-sim`) has a working combined
simulator: the nav sim and the auto-aim sim on one Sentry, a four-plate
opponent, and one controller. Every commit in it since ArcSim's pin is
simulator-only.

## Decision

The test for where code lives is: **if it exists only because we simulate,
it lives here; if it runs on the real robot, it stays in its own repository.**

- `sentry_sim` and `sentry_autoaim_sim` move into `simulation/`. Their
  history comes with them (git filter-branch, then a merge). Package names
  and layout are unchanged.
- ArcSim builds and runs them in its own image. Production code is mounted
  read-only from `deps/` at its pin and built in the same workspace, never
  copied.
- `./arc` is the one front door: `bootstrap`, `up --drive`, `control`,
  `check --live`, `test`, `down`.
- The controls copies stay, untouched, as the fallback until the acceptance
  tests pass here. A separate MR in `controls_odin1_nav` removes them later.

What stays external is listed in [../MIGRATION.md](../MIGRATION.md) and
[../../CURRENT_STATUS.md](../../CURRENT_STATUS.md): controllers, Nav2,
localization, mission logic, the CV detector, tracker, processor and solver,
hardware drivers, and deployment profiles.

## Consequences

- One clone and one command set for teammates. Simulator changes are reviewed
  here.
- Until the cutover there are two copies. Simulator changes made in controls
  in the meantime must be re-imported (the filter is deterministic; see
  MIGRATION.md).
- ArcSim now carries the 44 MB of CAD meshes (pack size about 15 MB).
- The contract tests check the simulator side against this repository and the
  production side against the pins.
- The packages still have their controls-era shape. Splitting them into
  opponents, virtual hardware and truth packages is a later, separate change.
