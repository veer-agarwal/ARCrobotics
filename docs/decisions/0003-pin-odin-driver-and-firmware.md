# 0003: Pin a matched Odin1 driver and firmware

- Status: accepted
- Date: 2026-07-24

## Context

Manifold's Odin ROS driver contains a precompiled host SDK and uses a
versioned protocol to communicate with device firmware. The `v0.13.0` driver
requires firmware compatibility version `v0.13.0` or later. Manifold's
current wiki documents firmware `v0.13.1` as supported by that driver.

The connected device was detected over USB 3.2 and completed a version
handshake with driver `v0.13.0`. The handshake reported an older device
software stack, including SoC version `V0.8.1`, so the driver rejected the
connection and requested firmware `0.13.0`.

As of 2026-07-21, Manifold's Odin-Nav-Stack also pins driver commit
`13aa528b1da581e2168ac858f8b144f0b4438a7a` (`v0.13.0`) and advises updating
the driver and firmware together.

An official firmware `0.13.1` upgrade from the connected device's firmware
`0.8.0` was attempted twice with the documented `0.4.9_aarch64` updater. Both
attempts transferred the main image but failed before commit when starting the
required `db.bin` transfer. The `0.5.0_aarch64` updater correctly refused the
old firmware without modifying the device.

## Decision

Pin `odin_ros_driver` to commit
`13aa528b1da581e2168ac858f8b144f0b4438a7a`.

Upgrade the device only with firmware and an updater or patch path obtained
from an official Manifold channel. Do not bypass the driver's version check,
alter firmware package contents, or substitute an old host SDK to force
communication with the current firmware.

Do not commit device serial numbers, retrieved calibration files, logs, maps,
or firmware packages.

## Consequences

- Driver source and container dependencies can be built reproducibly now.
- Publishing topics and TF is blocked until Manifold provides a successful
  upgrade path from firmware `0.8.0`.
- Firmware upgrades must run with the ROS driver stopped, stable device power,
  and a USB 3 connection.
- A future driver or firmware change must update the pinned manifest and
  supersede this record if it changes the compatibility policy.

## Follow-up outcome

On 2026-07-24, Manifold support provided the required intermediate upgrade
guidance. The device was successfully brought to the compatible release and
then verified against the pinned driver. The live handshake reported driver
`0.13.0`, SoC `0.13.1`, daemon `0.6.1`, SLAM `0.12.1`, kernel `5.10.209`, and
MCU `1.5.2`.

The earlier failed direct-upgrade attempts remain part of this record because
they explain why unsupported firmware jumps must not be improvised. The
compatibility policy and pinned driver decision are unchanged.
