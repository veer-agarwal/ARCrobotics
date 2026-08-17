# 0021: Keep the Hardware Bridge External

- Status: proposed
- Date: 2026-08-12

## Context

The reference sentry stack multiplexes vision, navigation, and referee data
over one MCU USB CDC connection. Its external `sentry_bridge.py` process is the
only owner of the real serial port. It exposes separate vision and radar PTYs.

The reference branch contains useful ROS message contracts, MCU code, bridge
code, and protocol self-tests. The code defines a 39-byte `ST` telemetry frame.
Older prose describes a 27-byte frame because it omits three measured-velocity
values. [ADR 0022](0022-use-the-reference-code-st-frame.md) makes the code
layout authoritative.

The bridge file in this branch is a backup of a process from another
repository. Its source revision and license are not established in this
workspace. Copying it would also duplicate ownership of the MCU serial port.

This navigation project also owns Odin-based odometry and TF. The reference
bridge publishes estimated chassis odometry and a body transform that conflict
with this architecture.

## Proposal

Keep the physical MCU bridge in the MCU firmware repository. Require it to be
the only process that opens `/dev/ttyACM*`. Preserve its vision and radar PTY
split, CRC checks, stream resynchronization, serial lock, command timeout, and
zero-command shutdown burst.

Keep the reference-compatible `rm_decision_interfaces` package in this
workspace. Use the exact message names and fields so future behavior-tree and
bridge code can share a contract.

Use `ultraviolet_referee_sim` for explicit robotless state tests. It publishes
only `/game_status`, `/robot_status`, and `/all_robot_hp`. It does not publish a
velocity or `RobotControl`, open a serial port, or start automatically when
field data is absent.

Do not implement the physical transport in this branch. Before that work,
confirm the current MCU repository revision and license, axis conventions,
watchdog periods, and ownership of the vision and radar PTYs. Use the 39-byte
`ST` layout from ADR 0022 unless a later code revision explicitly supersedes
it.

## Alternatives

- Do not copy the legacy `rm_serial_driver`. It would compete with the bridge
  for the same serial port.
- Do not copy the backup `sentry_bridge.py`. Its source revision and license
  are not established.
- Do not let a fake publisher appear automatically. A silent fallback can make
  match logic run when real referee data has failed.
- Do not connect Nav2 velocity output in this branch. Chassis integration still
  needs a movement safety review.

## Effects

- Developers can build consumers of the real topic contract before the robot
  is present.
- An explicit fake source supports idle, running, and low-HP tests.
- The fake state cannot authorize or command physical movement by itself.
- The physical bridge remains a future integration step.

## Open risks

- The physical bridge source revision and license are not yet pinned here.
- The reference messages have no timestamp or source-health field. A future
  mission manager must measure receipt age locally and also consume bridge
  health.
- Nav2 goal authorization, cancellation, and hardware command gating still
  need a separate design.
