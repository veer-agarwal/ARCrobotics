# 0026: Restore Restricted Foxglove Visualization and Goal Input

- Status: accepted
- Date: 2026-08-16
- Supersedes: 0006
- Extends: 0025

## Context

XRDP uses software OpenGL on the Jetson and makes RViz CPU-intensive. Team
operators need remote map, TF, obstacle, costmap, odometry, and path displays.
They also need the RViz-equivalent pose tool for path preview and navigation.

The Foxglove WebSocket has no project authentication. A default bridge can
expose all topics, services, parameters, publications, and local assets.
Unrestricted remote publication would bypass the project's interface boundary.

## Decision

Install ROS 2 Humble `foxglove_bridge` version
`3.4.3-2jammy.20260725.213251` in the project image. Start it only when the
operator supplies `--foxglove`.

Publish container port 8765 only on Jetson `127.0.0.1`. Require an SSH tunnel
from the operator computer. Export only the documented visualization topics.
Disable services, parameters, assets, raw Odin clouds, and all client
publication except `/foxglove/goal_pose`.

In planning and navigation modes, convert a validated map-frame
`geometry_msgs/msg/PoseStamped` on `/foxglove/goal_pose` to the existing Nav2
`NavigateToPose` action. Do not start the adapter in mapping or localization.
Do not permit a Foxglove velocity topic.

Planning keeps its existing no-motion behavior tree and cannot publish a
velocity command. Navigation keeps its existing safety boundary and can
publish `/cmd_vel`; Foxglove does not change or bypass that boundary.

## Alternatives

- Keep remote RViz only. Rejected because XRDP uses CPU rendering.
- Expose the bridge on Wi-Fi. Rejected because it has no project login.
- Enable all Foxglove capabilities. Rejected because visualization does not
  require remote parameter, service, asset, or arbitrary publication access.
- Publish directly to `/cmd_vel`. Rejected because it bypasses Nav2 and the
  project's future movement authorization path.

## Effects

- Foxglove renders on the operator computer while ROS and CUDA remain on the
  Jetson.
- One SSH connection protects the WebSocket.
- Operators can use the same pose interaction for no-motion planning or Nav2
  navigation.
- Dense raw clouds require a later bandwidth review before they are exported.

## Open risks

- Goal publication is an operator command. Team procedures must distinguish
  no-motion planning from navigation before chassis integration is enabled.
- A compromised SSH account can reach the goal interface.
- Wi-Fi load and long-duration resource use need a connected Odin1 test.
