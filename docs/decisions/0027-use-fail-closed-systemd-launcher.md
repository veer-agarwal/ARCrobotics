# 0027: Use a Fail-Closed systemd Launcher

- Status: accepted
- Date: 2026-08-17
- Extends: 0023 and 0026

## Context

An operator currently starts `scripts/run.sh` in a terminal. Mapping stops if
an SSH or USB-network session closes unless the operator uses a terminal
multiplexer. A competition robot must keep its onboard process independent of
an operator-computer connection.

The launcher must preserve deployment-profile validation, the shared Odin1
hardware lock, Docker cleanup, and the distinction between no-motion planning
and navigation. An automatic restart can repeatedly reopen hardware after a
fault. Automatic navigation at boot can produce velocity output before the
future movement-authorization path is ready.

## Decision

Install one system-level `odin1-nav.service` that runs as the Jetson account
which owns the repository. Give only the service process the Docker
supplementary group. Keep the existing `scripts/run.sh` as the only mode
implementation.

Store one explicit mode, repository-relative deployment profile, and optional
Foxglove selection in `/etc/odin1-nav/launcher.env`. Require the operator to
stop the service before changing that file through the project control script.

Install the launcher with `disabled` mode. Do not start it or enable it at boot
during installation. Use `Restart=no`. Keep systemd journal output for remote
inspection. Give each managed hardware mode a deterministic container name.
On stop, send `SIGINT` to that container and wait for its removal before
systemd ends the service. Keep the existing foreground Docker Compose path for
normal cleanup.

Support headless mapping, localization, planning, navigation, and odometry.
Do not add local RViz or the high-load camera diagnostic to the managed
interface. Keep Foxglove optional and restricted by ADR 0026.

## Alternatives

- Do not require `tmux` for deployed operation. It is an operator-session tool,
  not a host supervisor.
- Do not duplicate Docker or ROS launch arguments in the unit. That would
  bypass `run.sh` validation and cleanup.
- Do not use `Restart=always`. A persistent hardware or configuration fault
  must stay visible and must not create a restart loop.
- Do not enable the unit at boot yet. Startup and physical movement
  authorization need a separate accepted design.
- Do not run the full service as root. Runtime outputs must remain owned by the
  Jetson project account.

## Effects

- Mapping continues after the operator disconnects from the Jetson.
- One command selects a reviewed mode and profile before another command
  starts it.
- The journal preserves service output after the network connection closes.
- Existing direct `run.sh` operation remains available for development.
- Installing for a different public account regenerates the host unit for that
  account and repository checkout.

## Open risks

- Docker-group access is root-equivalent. Install the launcher only for a
  trusted team account and protect write access to its repository.
- The unit shutdown path needs a connected Odin1 test for every hardware mode.
- Journal retention and disk use need a long-duration robot test.
- Automatic boot startup, health reporting, MCU watchdogs, and movement
  authorization remain future decisions.
