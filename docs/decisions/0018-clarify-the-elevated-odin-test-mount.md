# 0018: Clarify the Elevated Odin Test Mount

- Status: accepted
- Date: 2026-08-12
- Supersedes: the physical-tilt description in 0015

## Context

ADR 0015 described the test Odin as physically tilted. The Odin is elevated at
the front center of the test robot. Its optical face points forward. Its case
roll is intentional, but physical tilt was not the cause of the floor-mapping
failure.

The saved quaternion also converts between Odin sensor axes and the project
robot axes. Do not interpret that quaternion as a direct visual measurement of
case tilt.

## Decision

Describe the current mount as elevated and front-facing with intentional case
roll. Keep the measured transform in `odin1_test_mount.yaml`. Continue to
classify the floor relative to calibrated `turret_link`.

## Effects

- The transform and ground-filter implementation do not change.
- A different mount position or orientation still requires calibration and new
  maps.
- Documentation no longer attributes the floor failure to physical tilt.
