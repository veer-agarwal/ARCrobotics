# 0012: Ray-Trace the Nav2 Map with OctoMap

- Status: accepted
- Date: 2026-08-09
- Supersedes: the PCD projection method in 0007

## Context

The Odin1 saves its proprietary localization map and publishes a registered
SLAM cloud. Nav2 also needs a 2D occupancy grid with occupied, free, and
unknown cells.

The first converter projected PCD points into grid cells. It could mark a cell
as known only when that cell contained a point. It did not know the sensor
origin for each observation, so it could not mark visible space as free.
Manifold's public
[Odin-Nav-Stack](https://github.com/ManifoldTechLtd/Odin-Nav-Stack) PCD
converter uses the same point-projection method.

The Odin1 ROS interface does not publish a 2D occupancy grid.

## Decision

Keep SLAM, pose estimation, map storage, and relocalization on the Odin1. Run
ROS 2 OctoMap Server during mapping. Give it `/odin1/cloud_raw` and the Odin
`odom -> lidar` transform.

Filter invalid raw returns before OctoMap. Remove non-finite points and points
less than 0.10 m from the lidar origin. Keep each cloud's original frame and
timestamp so OctoMap uses the Odin TF for the observation.

OctoMap ray-traces each raw depth observation in 3D. Save its
`/mapping/occupancy` projection as the paired Nav2 map. Continue to save the
Odin `.bin` and the accumulated SLAM PCD from the same session.

Start with 0.1 m voxels and a 5.0 m sensor range. Project the vertical volume
from -0.1 m to +1.0 m relative to the Odin odometry origin. Keep these values
in `octomap_mapping.yaml` and copy the file into each saved map directory.

A 2026-08-09 room test rejected the first -0.1 m to +0.1 m projection band.
The raw depth rays descended toward the floor, but the thin band projected
only their short sensor-height sections. The result contained too much unknown
space. A second test widened the band, but floor returns became occupied
because their 0.1 m voxels overlapped the lower limit.

Do not use OctoMap's PCL ground-plane filter. During the moving hardware test,
many real Odin frames did not contain a plane that its RANSAC configuration
could identify. Each failed fit treated the floor as an obstacle. Keep the
measured handheld floor, near z=-0.23 m, below the 2D projection instead.

An isolated test supplied a dense floor plane at z=-0.23 m and a short wall.
Ground filtering produced 1,372 free cells, 10 occupied wall cells, and 340
unknown cells. The real input later rejected this method. A live service test
then cleared a 0.45 m box around the current pose. The pose cell changed from
occupied to free. Occupied cells decreased from 865 to 767, and free cells
increased from 301 to 399.

Do not call OctoMap's `clear_bbox` service repeatedly while raw clouds arrive.
A 2 Hz hardware test kept the pose cell free but made OctoMap Server terminate
with `SIGSEGV` after approximately 80 seconds. Use the projection limit to
exclude the measured floor. Test this limit again after the final mount is
installed.

A stationary hardware sample contained 49,152 raw points. It contained 1,309
points less than 0.10 m from the lidar origin. These endpoints occupied the
map cell at the current pose. The minimum-range filter removes this invalid
near-origin cluster without removing normal obstacle returns.

A 123-second stationary hardware test kept the pose cell free in two samples.
OctoMap stayed active, the PCL RANSAC errors did not recur, and all mapping
processes stopped cleanly.

## Effects

- Visible space can become free without a point in every 2D cell.
- Occupied endpoints remain separate from unknown space.
- The Jetson performs occupancy integration, but it does not run a second SLAM
  or localization system.
- Raw observations and Odin poses must have compatible timestamps and TF.
- A real obstacle closer than 0.10 m does not enter the mapping OctoMap. This
  distance is inside the provisional robot footprint.
- The provisional projection band and sensor model need another room map and a
  final-mount hardware test.
- The old PCD converter remains available only for old-map diagnostics. It is
  not part of the map-save workflow.
