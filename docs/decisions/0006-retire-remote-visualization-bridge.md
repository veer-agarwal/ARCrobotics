# 0006: Remove Remote Visualization

- Status: accepted
- Date: 2026-07-25
- Supersedes: 0004

## Context

The WebSocket view was difficult to use. It also added a ROS package, launch
file, network port, run mode, and guide. These items did not help the current
mapping milestone.

## Decision

Remove the remote bridge and its files. Use one mapping command.

- `./scripts/run.sh mapping MAP_NAME` starts headless mapping.
- `./scripts/run.sh mapping MAP_NAME --visualize` also starts local RViz.

## Effects

- Mapping has one entry point.
- The Jetson does not publish a visualization port.
- Local RViz needs the Jetson X11 desktop.
- A future remote view needs a new workflow and security decision.
