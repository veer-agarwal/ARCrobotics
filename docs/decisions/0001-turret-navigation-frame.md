# 0001: Use the turret as the navigation body

- Status: accepted
- Date: 2026-07-22

## Context

The future robot's chassis will rotate continuously as an evasive behavior.
The Odin1 will be mounted on the yawing part of the turret, which does not
pitch. Navigation commands and localization should be expressed relative to
the turret rather than the spinning chassis.

## Decision

Treat the yawing turret as the robot body used by localization and navigation.
The Odin1-to-turret mounting transform is rigid and can therefore be described
by a static transform once its translation and orientation are measured.

During the handheld milestone, the Odin1's vendor-provided frames will be used
without introducing chassis frames.

## Consequences

- Chassis rotation does not need to be modeled for the first mapping and
  relocalization milestone.
- The eventual drive controller must know the turret-to-chassis yaw angle and
  transform turret-frame velocity commands into chassis/wheel commands.
- Nav2's collision model cannot assume that a non-circular chassis footprint
  remains aligned with the turret. A conservative circular footprint is the
  initial safe choice.
- We must avoid publishing competing transforms for the same child frame when
  adapting the Odin1 driver's transform tree for Nav2.
- The exact final frame names and transform direction remain open until the
  Odin1 ROS 2 driver is running and its published frames have been inspected.

