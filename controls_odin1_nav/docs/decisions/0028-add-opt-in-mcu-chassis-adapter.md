# 0028: Add an Opt-In MCU Chassis Adapter

- Status: accepted
- Date: 2026-08-22
- Supersedes the no-adapter part of: 0021

## Context

Navigation produces collision-monitored `geometry_msgs/msg/Twist` commands on
`/cmd_vel`, but no component forwards them to the sentry MCU. The team needs a
bench-verifiable path from Nav2 to the existing external MCU bridge before it
runs a moving Odin1 navigation test.

The MCU firmware repository owns `sentry_bridge.py`. That process must remain
the only owner of the real USB CDC device. It exposes a radar PTY carrying
velocity, authority, command echo, and referee frames.

The connected firmware accepted a bench velocity marker and returned it in
the 39-byte `ST` frame. It also retained the last commanded translation when
authority was removed without first accepting an explicit zero. Shutdown must
therefore make zero authoritative before it releases control.

## Decision

Keep `sentry_bridge.py` external and pin its reviewed file by SHA-256. Start it
as a child of navigation only when the operator supplies `--enable-chassis`.
Pass only its radar PTY into the ROS container. No ROS process opens
`/dev/ttyACM*`.

Start `mcu_velocity_adapter.py` only in opt-in navigation. It subscribes to
the final Collision Monitor `/cmd_vel` output and:

- limits planar translation to 0.20 m/s by vector magnitude;
- limits rotation to 0.35 rad/s;
- rejects non-finite and non-planar commands;
- replaces commands older than 0.25 seconds with zero;
- sends A5 velocity and A3 authority frames at 20 Hz;
- keeps gimbal scanning disabled;
- publishes decoded MCU command echoes on `/mcu/cmd_vel_echo`;
- publishes echo freshness on `/mcu/bridge_healthy`; and
- sends repeated zero commands with valid authority before it releases
  authority during shutdown.

If the adapter exits, shut down the complete navigation launch. Mapping,
localization, planning, Foxglove, and navigation without `--enable-chassis`
remain unable to command the MCU.

## Alternatives

- Open `/dev/ttyACM*` from ROS. Rejected because it would compete with the
  vision and telemetry bridge.
- Forward a Foxglove velocity topic. Rejected because it bypasses Nav2 and
  Collision Monitor.
- Enable the adapter for every navigation run. Rejected because deployment
  and visualization tests must remain non-actuating by default.
- Compare echoed values for exact equality. Rejected because the MCU applies
  configured axis signs and converts angular velocity to controller units.

## Effects

- The same `/cmd_vel` used by Nav2 reaches the MCU through the reviewed bridge.
- Bench testing can verify transport without an Odin1 or attached motors.
- The managed launcher can keep both processes alive after SSH disconnects.
- The Jetson service account needs access to the MCU CDC device.

## Open risks

- The independently rotating competition chassis still needs measured axis,
  angular-unit, stopping-distance, footprint, and emergency-stop tests.
- The current MCU firmware does not clear its stored translational command
  merely because an `SX` frame removes authority. The adapter's explicit-zero
  sequence covers normal timeout and shutdown, but the firmware should also
  be hardened before competition.
- A sudden Jetson power loss relies on the MCU vision-offline emergency path.
- The pinned external bridge must be reviewed again before its checksum is
  updated.
