# 0005: Support local RViz for mapping diagnostics

- Status: accepted
- Date: 2026-07-24

## Context

The remote Foxglove bridge remains useful for monitoring from another
computer, but its panel and connection model add unnecessary complexity while
learning ROS and diagnosing the first room-scale Odin maps. The Jetson is
currently operated with a local X11 desktop and its NVIDIA container runtime
can expose the graphics libraries and devices RViz needs.

The immediate milestone needs an easy way to compare the Odin SLAM cloud, raw
cloud, odometry, and TF tree. This is a development workflow rather than the
eventual headless competition runtime.

## Decision

Install ROS 2 Humble RViz in the development image and provide one project
launcher that starts Odin mapping and RViz in the same ROS graph.

Store a project-owned RViz layout with `odom` as the fixed frame, the SLAM
cloud enabled using best-effort QoS, the raw cloud disabled by default, and TF
and odometry displays enabled.

Launch RViz through a host-side wrapper that passes the active X11 socket,
enables the NVIDIA graphics/display driver capabilities, grants X access only
to the current local user, and revokes that access when the command exits.

## Consequences

- A developer at the Jetson can start mapping and its diagnostic view with one
  command and does not need to understand container display forwarding first.
- RViz sees the same in-container ROS graph as the Odin driver, so no DDS
  network configuration is required.
- The image is larger because it includes RViz and its graphical dependencies.
- Rendering point clouds consumes Jetson GPU and memory resources. This
  launcher is for bring-up and diagnosis, not the final headless navigation
  runtime.
- The wrapper requires an active Jetson X11 desktop. It does not support plain
  SSH or Wayland-only sessions.
- The Foxglove decision remains unchanged for visualization from another
  computer.
