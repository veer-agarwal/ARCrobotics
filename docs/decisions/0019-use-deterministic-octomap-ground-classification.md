# 0019: Use Deterministic OctoMap Ground Classification

- Status: accepted
- Date: 2026-08-12
- Supersedes: the stock PCL ground-filter clauses in 0016

## Context

The calibrated mount makes `turret_link` level with the robot floor. A new
hardware run confirmed that most floor samples were near `z=0` in this frame.
The stock OctoMap Server still reported `No ground plane found in scan`.
During those frames, some floor samples became occupied endpoints. The 2D map
then showed black cells on clear floor directly in front of the robot.

The NYU sentry reference stack also classifies ground before it builds a 2D
map. It uses a different LiDAR, line-fit segmentation, LaserScan, and SLAM
Toolbox. Its device-specific implementation does not apply to the Odin, but
its separation of ground clearing from obstacle marking does apply.

## Decision

Keep Odin SLAM, OctoMap storage, ray tracing, services, and 2D projection.
Replace only the stock per-frame PCL plane fit with the project executable
`calibrated_octomap_server`.

The executable derives from ROS 2 Humble `octomap_server` 2.3.1. For each
filtered cloud, it does these actions at the original cloud timestamp:

1. Transform the points from `lidar` to calibrated `turret_link`.
2. Discard points outside the configured input limits.
3. Classify points from -0.04 m through +0.04 m as ground.
4. Classify points above +0.04 m through +0.50 m as obstacles.
5. Transform both classes to `odom`.
6. Insert ground rays and their endpoints as free.
7. Insert obstacle rays as free and obstacle endpoints as occupied.

An occupied endpoint wins if ground and obstacle observations share one 3D
voxel in the same scan. Keep the existing 0.20 m minimum range, body filter,
0.075 m input voxel filter, 2 Hz input limit, 0.10 m OctoMap resolution, and
5 m maximum ray length.

Set `filter_ground_plane` to `false`. Do not run the stock PCL ground fit in
parallel with calibrated classification.

## Alternatives

- Do not increase the ground tolerance to hide the error. A larger value can
  remove real low obstacles.
- Do not use the sentry stack's LiDAR height, range, or level-sensor settings.
- Do not replace Odin localization with SLAM Toolbox. That is a separate
  architecture decision.
- Do not clear the robot area with repeated OctoMap service calls. The earlier
  hardware test made OctoMap Server terminate.

## Effects

- Ground classification no longer depends on a successful plane fit in each
  sparse, filtered frame.
- A measured floor endpoint becomes known free instead of remaining unknown.
- Mapping still depends on correct mount calibration and a locally flat floor.
- Obstacles 0.04 m or less above the calibrated floor are treated as ground.
- A mount change requires calibration and a new map.

## Verification

The C++ tests verify the height boundary, explicit free ground endpoint, and
occupied-endpoint precedence.

On 2026-08-12, the stationary mounted Odin ran the new server for more than
four minutes. Ten consecutive grids each contained 20 free cells and zero
occupied cells in the robot-frame region 0.25 m to 0.75 m ahead and 0.20 m to
each side. Across 11 sampled clouds, 31 of 34 repeatedly observed floor-only
cells were free. The three other cells were outside this front acceptance
region. The map kept 79 of 80 repeatedly observed wall or furniture cells
occupied.

The filtered cloud rate was approximately 1.73 Hz. The run had no RANSAC,
ground-plane, recurring TF, message-queue, heap, or process errors. All
processes stopped cleanly. A slow moving map, save, and relocalization test
remain.
