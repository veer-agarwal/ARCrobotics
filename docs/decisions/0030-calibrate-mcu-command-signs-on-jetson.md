# 0030: Calibrate MCU Command Signs on the Jetson

- Status: accepted
- Date: 2026-08-22
- Clarifies: 0028

## Context

The connected MCU board is already flashed with external X sign `-1` and Y
sign `+1`. A no-actuator bench test observed those signs in its accepted
command echo. ROS and Nav2 must keep `+vx` gimbal-forward and `+vy`
gimbal-left, and the team does not want to reflash working controller firmware
only to adapt that interface convention.

The MCU must continue to own the gimbal-to-chassis yaw rotation. Moving that
rotation to the Jetson would require fresh turret-angle state in the actuator
path and would duplicate controller behavior.

## Decision

Keep ROS velocity commands in the gimbal/lidar frame. Add explicit command and
echo signs to the deployment profile. Immediately before the Jetson writes an
MCU velocity frame, apply the profile's wire signs. After the Jetson decodes
accepted-command telemetry, apply the profile's echo signs and angular scale
before publishing `/mcu/cmd_vel_echo`.

For the currently flashed board:

```text
ROS command -> MCU wire:  (vx, vy, wz) -> ( vx, -vy, wz)
MCU echo    -> ROS echo:  (vx, vy, wz) -> (-vx, -vy, wz)
```

The board then applies its existing X `-1`, Y `+1` calibration. The shared
controller command has the same X and Y signs as right-stick up and left. The
MCU still rotates those gimbal-relative commands to the chassis frame.

Require each configured sign to be exactly `-1` or `1`. Keep the section out
of the map-making identity because interface calibration does not change the
mapped geometry. Old profiles without the section receive the current-board
defaults so existing saved maps remain loadable.

## Alternatives

- Reflash the MCU with Y sign `-1`. Rejected because the Jetson can adapt the
  existing verified transport without a controller firmware deployment.
- Negate Nav2 or TF axes. Rejected because it would corrupt standard ROS frame
  semantics throughout planning and visualization.
- Rotate commands into the chassis frame on the Jetson. Rejected because the
  MCU already owns the measured gimbal-to-chassis transform.

## Effects

- Nav2, Foxglove, and `/mcu/cmd_vel_echo` use conventional ROS signs.
- A new deployment profile records the board-interface calibration.
- Existing maps remain valid after a sign correction.
- A firmware reflash is not required for the current board.

## Open risks

- Positive rotation has not completed a wheels-up direction test.
- The no-actuator bench did not verify motor or chassis motion.
- A board with different flashed signs needs its own one-axis-at-a-time bench
  calibration before chassis output is enabled.
