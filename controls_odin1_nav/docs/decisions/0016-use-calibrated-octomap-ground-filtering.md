# 0016: Use Calibrated OctoMap Ground Filtering

- Status: accepted
- Date: 2026-08-09
- Supersedes: the minimum-range, fixed floor-height, and disabled ground-filter
  clauses in 0012

## Context

Nav2 needs a paired occupancy grid with free floor and occupied barriers. A
fixed vertical band in `odom` cannot identify the floor when the mounted Odin
changes height or attitude. Removing floor endpoints before ray tracing also
removes the observations that identify free space.

An earlier test gave the stock OctoMap PCL filter dense uncalibrated input.
Some frames did not produce a plane, so floor points became occupied. Repeated
`clear_bbox` calls removed those cells but later made OctoMap Server crash.

The current mount supplies the ground-aligned `turret_link` frame. A mapping
prefilter can now remove invalid, near-sensor, robot, and self returns before
ground extraction.

## Decision

Continue to use OctoMap Server for the paired Nav2 map. Keep `odom` as its
world frame and use calibrated `turret_link` as its ground-filter base frame.

Before OctoMap insertion:

1. Remove non-finite returns and returns closer than 0.20 m to the lidar.
   Manifold specifies 0.20 m as the sensor minimum range.
2. Remove the measured Odin self-return and the padded test-robot volume.
3. Keep one representative point per 0.075 m voxel in each frame.
4. Publish no more than 2.0 filtered frames per second. This rate is for a
   slow mapping pass.
5. Drop a frame if fewer than 100 filtered points remain.
6. Preserve the original `lidar` frame and timestamp for ray tracing.

Keep the first 0.20 m of the Odin's front field of view clear of robot parts.
This physical mount rule is separate from discarding measurements inside the
sensor minimum range.

Use OctoMap's ground filter in `turret_link`. Accept input from -0.04 m to
+0.50 m relative to the robot ground plane. Set `ground_filter.distance` to
0.04 m, `ground_filter.angle` to 0.15 radians, and
`ground_filter.plane_distance` to 0.05 m. Ground points supply clearing rays
but do not become occupied endpoints. Non-ground points can mark occupied
cells.

Use the wide -0.30 m to +1.00 m `odom` projection band only to select the
world volume published in the 2D grid. Do not use this band to identify the
floor. Keep 0.10 m map resolution and a 5.0 m maximum sensor range.

Keep OctoMap output non-latched. Publish its 2D grid internally on
`/mapping/occupancy_volatile`. A project relay retains only the latest grid and
publishes it with transient-local durability on `/mapping/occupancy`. RViz and
Nav2 Map Saver use the retained public topic. This avoids preparing unused 3D
OctoMap outputs for each frame while preserving late-subscriber map access.
The 0.075 m per-frame voxel reduction and 2.0 Hz publish limit provide the
other processing limits.

Save `octomap_mapping.yaml` and `odin1_test_mount.yaml` with each map pair.

## Alternatives

- Do not return to a narrow fixed `odom` height band. It depends on one mount
  height and leaves visible floor unknown.
- Do not remove all floor points before OctoMap. Their rays establish free
  space.
- Do not clear the robot area with repeated `clear_bbox` calls. The hardware
  test made OctoMap Server terminate.

## Effects

- Floor observations can clear the grid without marking the floor occupied.
- Robot and self returns do not occupy the current pose.
- A cell hidden by the robot body can remain unknown until another observation
  ray crosses it.
- The calibration and flat-ground assumption remain provisional. A mount
  change requires recalibration and new maps.
- Sloped ground and moving-map stability still need hardware tests.

## Verification

A 2026-08-09 live hardware sample had no occupied grid cell within 0.20 m of
`base_footprint`. The nearest occupied cell was approximately 0.201 m away and
matched the nearby barrier. The base cell was unknown because the robot body
occluded it. The 0.20 m input cutoff means this sample does not independently
verify ground rejection. It verifies the stationary data path. A moving test
must show that visible floor beyond 0.20 m becomes free.

A final live tuning run continued for more than two minutes. It published at
an effective 1.68 Hz with a median of approximately 3,794 points per frame.
OctoMap had zero queue drops and no RANSAC failures, TF errors, or repeated
error output. The retained map reached Nav2 Map Saver, and the save completed.
