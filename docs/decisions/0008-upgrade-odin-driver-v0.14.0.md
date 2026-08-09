# 0008: Upgrade the Odin1 Driver to v0.14.0

- Status: accepted
- Date: 2026-08-09
- Supersedes: the driver pin in ADR 0003

## Context

The project used Odin ROS driver `v0.13.0`. Its process sometimes reported
heap corruption during shutdown. One extended diagnostic attempt also caused
the Jetson to stop responding.

Manifold published tag `v0.14.0` at commit
[`6f993ccc4ccad9395bfc68bc3235f993d83c4fe6`](https://github.com/manifoldsdk/odin_ros_driver/commit/6f993ccc4ccad9395bfc68bc3235f993d83c4fe6).
Manifold states that this revision fixes an SDK USB memory leak and a
`transfer no mem` error. Its executable reports driver version `0.14.0` and
still requires firmware `0.13.0` or newer. The changelog calls the same
release `0.14.1`; use the Git tag and commit as the authoritative project
identity.

The upstream ROS 2 launch file supplies a `config_file` parameter, but the
executable still ignores it. The project compatibility patch remains
necessary and applies to the new revision.

## Decision

Pin `odin_ros_driver` to commit
`6f993ccc4ccad9395bfc68bc3235f993d83c4fe6` from tag `v0.14.0`.

Keep firmware `0.13.1`. Do not change the firmware for this driver update.
Keep the project `config_file` compatibility patch.

Record the ARM host SDK archive SHA-256 as
`4e31dcf09afcd0c0028e3f424182195dad4fb1f5d631e1f7e6d066eabb344724`.

## Effects

- New setups import the exact tested driver commit.
- Preflight rejects another driver revision.
- The project receives Manifold's USB memory fixes.
- A successful smoke test cannot prove that an intermittent shutdown defect
  is absent. Continue to report and check abnormal exits.
- The firmware controls in ADR 0003 remain in effect.

## Validation

On 2026-08-09, the driver and project packages built on the target Jetson. All
14 project package tests passed. Passive preflight passed, and the Odin1
reported driver `0.14.0` with firmware `0.13.1` over USB 3.2.

Short odometry, mapping, and localization starts activated the Odin1 streams.
The captured mapping shutdown did not report heap corruption. The vendor
process did not exit during ROS launch's five-second grace period, so ROS
launch sent `SIGTERM`. USB stayed connected, and localization started after
mapping. These short tests do not prove that the intermittent shutdown defect
is fixed.
