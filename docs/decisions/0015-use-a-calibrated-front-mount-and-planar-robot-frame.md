# 0015: Use a Calibrated Front Mount and Planar Robot Frame

- Status: accepted
- Date: 2026-08-09
- Supersedes: the handheld frame and footprint clauses in 0001, 0010, 0011,
  0013, and 0014

## Context

The Odin1 is at the front center of a 0.3048 m square test robot. Its optical
face points forward. The module has its current case roll and tilt.

Nav2 previously used the rolled `imu` frame as its robot frame. The raw cloud
therefore put floor returns inside the fixed costmap height band. Live floor
cells became lethal near the sensor and cleared again when the sensor moved.
The error was in the Nav2 projection, not Odin SLAM.

Eight stationary cloud samples measured the floor normal and the current mount.
The floor-fit residual at the 95th percentile was 0.0173 m.

## Decision

Use `turret_link` at the square center on the ground. Its positive X axis
points through the front face. Its positive Z axis points up.

The measured `turret_link -> imu` mount has these values:

- Translation: `(0.1524, 0, 0.11544)` m
- Quaternion XYZW: `(0.730084, 0.031323, -0.033541, 0.681814)`

The Odin driver owns `odom -> imu -> lidar` and the localization relation
between `map` and `odom`. Do not publish a second parent for those frames.
Publish the inverse static transform from `imu` to `turret_link`. Derive a
yaw-only `odom -> base_footprint` transform from Odin odometry. Publish the
corrected planar odometry on `/robot/odometry`.

Use this test footprint:

```text
[(0.1524, 0.1524), (0.1524, -0.1524),
 (-0.1524, -0.1524), (-0.1524, 0.1524)]
```

Use 0.02 m footprint padding and 0.18 m inflation for the current tests. This
radius encloses the 0.1724 m padded inscribed radius.

Classify raw points in `turret_link`. Keep the raw `lidar` coordinates and
header in each output so Nav2 ray tracing starts at the real sensor origin.
Publish two topics:

- `/odin1/cloud_obstacles` marks points from 0.04 m to 0.50 m above the test
  robot ground plane.
- `/odin1/cloud_clearing` supplies clearing rays from -0.10 m to 0.50 m.

Remove the measured Odin self-return and the padded test-robot volume from
both outputs. Use the obstacle topic for marking and the clearing topic only
for clearing. Collision Monitor uses only the obstacle topic.

Keep the mapping OctoMap input separate. It needs raw floor endpoints to find
free space.

## Effects

- Nav2 receives a level robot pose while Odin keeps its original TF ownership.
- Floor returns clear free space but do not mark obstacles.
- The current case roll is valid. Changing the mount angle, position, or height
  requires a new calibration and new maps.
- The square is a test footprint. An independently rotating square chassis
  needs a swept circular footprint or a dynamic chassis model before movement.
- The measured defaults are not universal Odin1 calibration values.
