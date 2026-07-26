# 0004: Use a scoped Foxglove bridge for remote visualization

- Status: superseded by 0006
- Date: 2026-07-24

## Context

The Jetson container is intentionally headless, and rendering large point
clouds locally would compete with navigation workloads for memory and GPU
resources. Direct remote RViz would require exposing DDS discovery and data
traffic from the container, matching ROS distributions and middleware on the
operator PC, and troubleshooting multicast behavior across the local network.

The immediate requirement is read-only inspection of Odin mapping, odometry,
and transforms from a separate PC on the same trusted network.

## Decision

Run `foxglove_bridge` in the same container and ROS graph as the Odin driver.
Publish its WebSocket server on Jetson TCP port `8765` and connect the operator
PC using `ws://JETSON_IP:8765`.

Allow subscriptions only to `/odin1/*`, `/tf`, and `/tf_static`. Disable
client topic publication, services, parameters, and asset retrieval. Retain
connection-graph inspection for diagnostics.

Keep direct remote RViz/DDS networking outside the supported path until there
is a concrete need for ROS-native tools on the operator PC.

## Consequences

- The operator PC needs Foxglove but does not need ROS or Docker.
- Docker bridge networking can remain in place because only one TCP port is
  published.
- Point clouds are sent only when a Foxglove client subscribes, but they can
  still consume significant network bandwidth.
- The WebSocket is unencrypted and unauthenticated. It must remain on a
  trusted LAN and must not be exposed to the public internet.
- The restricted bridge is suitable for visualization but intentionally
  cannot send navigation goals, call services, change parameters, or retrieve
  robot assets.
- A future requirement for remote control must use a separately reviewed and
  authenticated interface rather than broadening this visualization bridge by
  default.
