# 0003: Pin the Odin1 Driver and Firmware Pair

- Status: accepted
- Date: 2026-07-24

## Context

The Odin1 driver contains a compiled host SDK. Its protocol must match the
device firmware.

Driver `v0.13.0` requires compatible firmware `v0.13.0` or newer. Manifold
supports firmware `v0.13.1` with this driver. Manifold also pins driver commit
`13aa528b1da581e2168ac858f8b144f0b4438a7a` in its navigation stack.

The original Odin1 had firmware `0.8.0`. Two direct `0.13.1` update attempts
failed during the `db.bin` transfer. Tool `0.5.0` correctly rejected the old
firmware.

## Decision

Pin `odin_ros_driver` to commit
`13aa528b1da581e2168ac858f8b144f0b4438a7a`.

Use only update files and update paths from Manifold. Do not bypass version
checks. Do not change an update package. Do not use an old SDK to force a
connection.

Keep serial numbers, calibration, logs, maps, and firmware outside Git.

## Effects

- The driver build is reproducible.
- A driver or firmware change must update the pin and compatibility records.
- Stop the driver before a firmware update.
- Use stable power and USB 3 for a firmware update.

## Follow-up result

Manifold support supplied an intermediate update. The module now works with
the pinned driver. The hardware test reported these versions:

```text
ROS driver: 0.13.0
SoC:        0.13.1
Daemon:     0.6.1
SLAM:       0.12.1
Kernel:     5.10.209
MCU:        1.5.2
```

The failed direct attempts remain in this record. They show why the team must
not invent an update path.
