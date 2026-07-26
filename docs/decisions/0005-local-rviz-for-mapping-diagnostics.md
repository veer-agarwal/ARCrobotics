# 0005: Use Local RViz for Mapping Tests

- Status: accepted
- Date: 2026-07-24

## Context

Remote visualization was difficult to diagnose. The Jetson has an X11 desktop.
Its container runtime can supply the NVIDIA graphics devices to RViz.

The first mapping tests need a clear view of the SLAM cloud, raw cloud,
odometry, and TF.

## Decision

Install RViz in the ROS image. Store one project RViz configuration.

Use `odom` as the fixed frame. Show TF, odometry, and the best-effort SLAM
cloud. Keep the raw cloud off by default.

The host script supplies X11 and NVIDIA display access. It gives access only to
the current user. It removes the access when the command stops.

## Effects

- One command starts mapping and RViz.
- RViz uses the same ROS graph as the driver.
- The image is larger.
- RViz uses Jetson GPU and memory.
- Local RViz needs an X11 desktop. It does not work in a normal SSH session.

## Current command

Use `./scripts/run.sh mapping --visualize`. Use
`./scripts/run.sh mapping` for headless operation.
