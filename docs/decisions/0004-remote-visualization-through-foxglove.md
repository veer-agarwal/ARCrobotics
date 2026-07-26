# 0004: Use Foxglove for Remote Visualization

- Status: superseded by 0006
- Date: 2026-07-24

**Historical record:** ADR 0006 removed this feature. The bridge, port,
package, launch file, and procedure do not exist in the current project.

## Context

The first design needed read-only data on another computer. Remote RViz needed
ROS, DDS discovery, and network configuration on that computer.

## Decision

Run `foxglove_bridge` with the Odin1 driver. Publish TCP port `8765`. Permit
subscriptions only to `/odin1/*`, `/tf`, and `/tf_static`.

Do not permit remote publication, services, parameters, or asset access. Keep
the unauthenticated WebSocket on a trusted local network.

## Effects

- The remote computer needed Foxglove only.
- The Jetson published one TCP port.
- Point clouds could use high network bandwidth.
- The interface could not send goals or change the robot.
- A remote-control interface needed a separate security decision.
