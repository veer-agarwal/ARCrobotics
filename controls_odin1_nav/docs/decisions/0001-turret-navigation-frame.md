# 0001: Use the Turret as the Navigation Body

- Status: accepted
- Date: 2026-07-22

## Context

The chassis will rotate to evade impacts. The Odin1 will attach to the yaw-only
turret. Navigation must not rotate with the chassis.

## Decision

Use the turret as the localization and navigation body. The Odin1-to-turret
transform is static after the team measures the mount.

For handheld tests, use the Odin1 frames. Do not add chassis frames.

## Effects

- The first mapping tests do not need a chassis-rotation model.
- The future drive controller must transform turret commands to chassis
  commands.
- A non-circular chassis footprint rotates below the turret. Start with a safe
  circular Nav2 footprint.
- Do not publish two transforms for the same child frame.

## Follow-up observation

The driver publishes `odom -> odin1_base_link`. Raw clouds use
`odin1_base_link`. IMU messages use `imu_link`.

The turret frame and static transforms are not final. A handheld mode `2` test
verified that the Odin1 publishes `map -> odom` after relocalization. This
result does not change the decision.
