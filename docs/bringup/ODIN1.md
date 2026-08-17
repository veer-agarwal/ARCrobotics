# Use the Odin1

Use this guide for Odin1 odometry and mounted mapping. These commands do not
start Nav2 or move a robot.

## Verified versions

The project pins `odin_ros_driver` `v0.14.0` at commit
`6f993ccc4ccad9395bfc68bc3235f993d83c4fe6`.

A hardware test on 2026-08-09 reported:

```text
ROS driver: 0.14.0
SoC:        0.13.1
Daemon:     0.6.1
SLAM:       0.12.1
Kernel:     5.10.209
MCU:        1.5.2
USB:        3.2
```

The original module could not update directly from `0.8.0` to `0.13.1`.
Manifold support supplied an intermediate update. Do not invent a firmware
sequence. Use the [firmware guide](../firmware/ODIN1_UPGRADE.md).

Keep firmware, calibration, serial numbers, logs, recordings, and maps outside
Git.

Manifold documents slight point-cloud noise and inaccurate NTP time in firmware
`0.13.1`. This project has not measured these conditions. Validate device time
before you use it for sensor fusion or Nav2.

## Test mount and frames

Keep the Odin1 in the calibrated test mount for mapping, localization, and
planning:

- The test robot is 0.3048 m long and 0.3048 m wide.
- `turret_link` is at its center on the ground.
- Positive X points forward. Positive Y points left. Positive Z points up.
- The Odin optical face is at the front center and points forward.
- The Odin is elevated above the ground. Its current case roll is intentional.
- The modeled IMU origin is at `(0.1524, 0, 0.11544)` m in `turret_link`.

Manifold's [technical specifications][odin-specifications] give a 0.20 m
sensor minimum range. Keep the first 0.20 m of the front field of view free of
robot parts. The software also discards returns closer than 0.20 m. The
physical clearance rule and the measurement filter are separate requirements.

The measured mount is in
`config/deployments/current_test_setup.yaml` under `odin1.body_to_imu`. Do not
move or rotate the Odin inside the mount. Recalibrate the deployment profile
and make a new map after a mount change.

The driver keeps its `odom -> imu -> lidar` frames. The project adds the rigid
`turret_link` and the level `base_footprint` used by Nav2:

```text
odom
|-- imu -- lidar
|     `-- turret_link
`-- base_footprint
```

`turret_link` follows the full rigid mount. `base_footprint` has the same robot
origin but removes roll and pitch. `/robot/odometry` contains the corrected
planar pose and twist.

Planning and navigation keep `/odin1/cloud_raw` unchanged for diagnostics.
The obstacle filter classifies points in `turret_link`:

- `/odin1/cloud_obstacles` contains points 0.04 m to 0.50 m above the ground.
- `/odin1/cloud_clearing` retains floor endpoints for free-space ray tracing.

Mapping uses the same calibrated `turret_link` differently. Its prefilter
keeps valid floor endpoints. The project OctoMap extension classifies them by
height. Their rays and endpoints become free. It does not fit a new plane in
each frame.

See [ADR 0015](../decisions/0015-use-a-calibrated-front-mount-and-planar-robot-frame.md)
and [ADR 0019](../decisions/0019-use-deterministic-octomap-ground-classification.md).

## Set up the Odin1

**Host:** Run:

```bash
./scripts/setup.sh
```

Setup installs the USB rule, builds the image, imports the driver, applies the
driver patch, and builds the workspace. Reconnect the Odin1 after setup.

Then run:

```bash
./scripts/preflight.sh
```

Use `--probe-odin` only when no other driver or updater is active.

The build uses one worker. This limit reduces memory use on the 8 GB Jetson.

The vendor executable originally ignored its `config_file` parameter. Setup
applies this patch:

```text
ros_ws/patches/odin_ros_driver/0001-honor-ros2-config-file.patch
```

Setup does not apply the patch a second time.

## Start odometry mode

Keep the Odin1 stationary. Then run on the host:

```bash
./scripts/run.sh odometry
```

Press `Ctrl+C` to stop the driver. This mode disables recording, logs, RGB
data, RViz, and vendor demo processors.

## Make and save a map

Select an unbound deployment profile before you start. Its `map.name` must not
have an existing runtime map directory. Keep the Odin1 stationary. Then run on
the host:

```bash
./scripts/run.sh mapping config/deployments/current_test_setup.yaml
```

This command sets Odin1 map mode `1`. It starts an automatic recorder for
`/odin1/cloud_slam`. The recorder keeps one XYZ sample per 5 cm voxel. It
stops at one million samples to limit memory use.

Move the mounted test robot slowly after the ready message. Keep it level. A
hardware test saw unbounded Odin odometry after a rapid height change. A later
slow height test was stable. The test did not prove the cause.

To include RViz, use:

```bash
./scripts/run.sh mapping config/deployments/current_test_setup.yaml --visualize
```

For one short camera diagnostic, add `--camera`. This publishes the raw Odin
RGB image and adds significant host load. Stop that run after the image check.
Start the mapping-quality run again without `--camera`.

Read the [RViz guide](../visualization/RVIZ.md) for display checks.

Keep the mapping command open. From a second Jetson host terminal, run:

```bash
./scripts/save-map.sh config/deployments/current_test_setup.yaml
```

Use the same profile in both commands. The commands refuse a bound mapping
profile, a changed profile, or an existing map directory. See the
[deployment profile guide](../integration/DEPLOYMENT_PROFILE.md) for a new
robot, mount, or map.

During mapping, the Odin1 does SLAM and publishes its pose and raw depth cloud.
The mapping prefilter removes non-finite returns, returns closer than 0.20 m,
two measured Odin self-return lobes, and the padded test-robot volume. It keeps one
point per 0.075 m voxel in each frame and publishes at no more than 2.0 Hz.
This rate is for a slow mapping pass. The filter drops a frame if fewer than
100 points remain.

The project OctoMap server transforms the filtered cloud into calibrated
`turret_link`. It classifies floor by height without a PCL plane fit. Floor
rays and endpoints become free. Other points can mark obstacles. The server
publishes a non-latched internal grid. A project relay retains only the latest
2D grid on `/mapping/occupancy` for RViz and Map Saver.

The save command freezes the diagnostic PCD and saves the occupancy grid as
PGM and YAML files. It then sends `save_map=1` to the Odin driver. The driver
generates its localization map on the Odin1 and transfers it to the Jetson.

Keep the mapping command and Odin1 connected. The driver allows up to 120
seconds for generation. The project allows an additional 15 seconds for
startup and file handling.

Wait for this result:

```text
Map transfer completed and deployment profile sealed.
Odin map: .../runtime/maps/room_nav_test_02/odin_map.bin
Map cloud: .../runtime/maps/room_nav_test_02/source_cloud.pcd
Nav2 map: .../runtime/maps/room_nav_test_02/nav2_map.yaml
Deployment: .../runtime/maps/room_nav_test_02/deployment.yaml
```

Then stop mapping with `Ctrl+C`. The output directory also contains
`resolved_mapping.yaml`, `resolved_mount.yaml`, and `metadata.yaml`. These
files are runtime data and stay outside Git.

The Odin1 uses the proprietary `.bin` for localization. RViz can show the
`.pcd`. Nav2 uses `nav2_map.pgm` and `nav2_map.yaml` for global planning. All
four files describe the same mapping session.

OctoMap uses 0.1 m cells and a 5.0 m sensor range. It examines points from
-0.04 m to +0.50 m relative to the `turret_link` ground plane. Its wide
-0.30 m to +1.00 m `odom` projection band selects the published world volume;
it does not identify the floor. The dedicated 2D relay provides the
transient-local output required by Map Saver and the RViz map display without
latching all OctoMap outputs.

The values remain provisional. Change the source deployment profile only after
a controlled map test. Each new map directory contains a sealed profile and
the resolved settings that generated it. Recalibrate the profile and make a
new map if the mount changes.

White cells must fill visible floor space. Black cells must follow walls and
obstacles. Gray cells must contain only unobserved space. The cell below the
robot can stay gray while the body occludes it. Observe that cell from another
pose before you require it to become white. Reject a map if the robot starts
in a black cell. In a clear scene, reject the map if a black strip touches the
lidar axes or if any occupied cell is within 0.30 m of the sensor. Such cells
can be a fixed sensor self-return rather than the floor. See
[ADR 0020](../decisions/0020-filter-both-odin-self-return-lobes.md).

Older map builders either left visible floor unknown or marked it occupied.
Stock PCL ground fitting also failed on some calibrated real frames. Repeated
OctoMap bounding-box clearing caused a server crash. The current pipeline does
not use those methods.

The current server also requires an obstacle endpoint in two consecutive scans
before it marks a voxel. Move slowly. Pause for at least one second at each
viewpoint. Do not delete small occupied components from the saved 2D map; they
can be real thin obstacles.

A 2026-08-09 live hardware sample had no occupied cell within 0.20 m of
`base_footprint`. The nearest occupied cell was approximately 0.201 m away at
the nearby barrier. The base cell was gray because the body occluded it. This
test verified one stationary sample. The 0.20 m input cutoff means it did not
independently verify ground rejection or a complete moving map.

The first 2026-08-12 deterministic-classifier run continued for more than four
minutes. Ten consecutive grids kept all 20 cells from 0.25 m to 0.75 m ahead
and 0.20 m to each side free. It kept 79 of 80 repeatedly observed wall or
furniture cells occupied. The grid updated at approximately 1.73 Hz. The run
had no RANSAC, ground-plane, recurring TF, queue, heap, or process errors. It
stopped cleanly.

A later stationary run saved the corrected map as
`stationary_e2e_20260812`. It produced the Odin map, a 21 by 26 occupancy
grid, and an 18,368-point source cloud. Without moving the rig, Odin matched
the saved map in approximately four seconds. The `map -> odom` and
`map -> base_footprint` transforms were stable. Planner Server then produced
a 0.97 m path and changed it around a temporary software obstacle. This was
an unchanged-pose integration smoke test.

A subsequent slow moving room session saved `room_nav_test_02`. Odin
relocalized after the sensor was moved from its saved pose. Planner-only Nav2
then changed a persistent route around a physical obstacle for five
consecutive 1 Hz updates. This completes the flat-floor moving-map and dynamic
planning acceptance test. Sloped-floor and chassis-motion tests remain.

A same-pose comparison then tested six earlier maps. Three Odin `.bin` files
matched, but every paired old Nav2 grid put occupied cells under the current
padded square footprint. Three other Odin maps did not match within two
minutes. Do not use an Odin relocalization message alone to accept a map. Also
verify that the complete robot footprint is in known free cells.

## Inspect a saved map

Run this command from a Jetson desktop terminal:

```bash
./scripts/run.sh view-map runtime/maps/room_nav_test_02/deployment.yaml
```

The command starts Nav2 Map Server and RViz. It shows the occupancy map and its
source PCD in the `map` frame. It does not start the Odin1. Old map directories
do not support this command if they do not contain both files.

## Localize in an Odin map

Stop mapping before localization. Put the Odin1 within approximately 1 m and
10 degrees of a position on the original mapping path. Use a distinctive part
of the room. Start the device stationary. Then run:

```bash
./scripts/run.sh localization runtime/maps/room_nav_test_02/deployment.yaml \
  --visualize
```

Remove `--visualize` for headless operation. The run script validates the map
and generates a runtime-only mode `2` configuration. It does not modify the
saved `.bin`.

Wait for these driver messages:

```text
Custom map mode: 2
Relocalization map set successfully
relocalization success!
```

After the last message, check that RViz uses `map` as its fixed frame. The
pinned driver publishes the `odom -> map` TF edge only after a successful
match. TF also provides the inverse lookup that Nav2 needs. If the first match
fails, Manifold states that fallback SLAM continues and retries in the
background. Move the device slowly through a familiar area.

Use a stationary, single-view map only as an integration smoke test. On
2026-08-09, one such map did not match after more than two minutes. On
2026-08-12, the corrected `stationary_e2e_20260812` map matched at the
unchanged pose in approximately four seconds. Thus motion is not always
required. If a match does not occur, move slowly through a familiar area.
Use a moving map through a distinctive area for final acceptance.

Nav2 Map Server loads the paired `nav2_map.yaml` and publishes `/map`. RViz
shows this occupancy map when visualization is enabled. The command does not
run AMCL because Odin supplies the transform between `map` and `odom`. It also
does not start Nav2 planning, control, or behavior servers.

An integrated hardware test on 2026-08-09 loaded the `room_01` 64 by 60 grid,
activated Map Server, published `/map`, and reported Odin relocalization
success. All processes shut down cleanly.

Press `Ctrl+C` to stop Odin localization, Map Server, and RViz.

## Verified ROS interface

The team measured this interface on 2026-07-24 and checked the frame names
again with driver v0.14.0 on 2026-08-09. Rates are approximate.

| Topic | Mode | Rate | Frame data |
| --- | --- | ---: | --- |
| `/odin1/imu` | odometry | 400 Hz | `imu` |
| `/odin1/odometry` | both | 10.2 Hz | `odom` to `imu` |
| `/odin1/odometry_highfreq` | odometry | 400 Hz | High-rate odometry |
| `/robot/odometry` | hardware modes | 50 Hz | `odom` to `base_footprint` |
| `/odin1/cloud_raw` | both | 4 to 10 Hz | `lidar` |
| `/odin1/cloud_slam` | mapping | 10.3 Hz | On-device SLAM cloud |
| `/mapping/cloud_filtered` | mapping | Up to 2 Hz | Prefiltered rays in `lidar` |
| `/mapping/occupancy` | mapping | On change | Ray-traced 2D occupancy grid |
| `/odin1/cloud_obstacles` | planning or navigation | 4 to 10 Hz | Floor-free live obstacles |
| `/odin1/cloud_clearing` | planning or navigation | 4 to 10 Hz | Free-space ray endpoints |
| `/tf` | hardware modes | up to 50 Hz | Vendor and project frame chains |

Mode `0` did not publish the SLAM cloud. Mode `1` published it. The project has
verified Odin map saving. A mode `2` test on 2026-07-25 reported
`relocalization success!` and published a stable localization transform
between `map` and `odom`. This test did not include a full Odin1 power cycle.

## Known driver limits

- `sendrgbcompressed=1` does not start compressed RGB by itself. The driver
  also requires `sendrgb`. The project keeps both values off.
- The non-root container cannot use real-time scheduling. The driver uses the
  normal scheduler. The measured stream rates were stable.
- `Ctrl+C` stops the streams and releases USB. During final shutdown, the
  older vendor executable could report heap corruption. Manifold driver
  `v0.14.0` includes an SDK USB memory-leak fix. A short mapping test did not
  show heap corruption, but the process did not exit during ROS launch's
  five-second grace period. ROS launch sent `SIGTERM`. USB stayed connected
  and the next localization start worked. This short test does not prove that
  the intermittent defect is fixed.
- A 2026-07-25 test ended with a host USB disconnect and no automatic
  re-enumeration. The kernel log did not give a cause. If preflight reports
  that `2207:0019` is absent after shutdown, power-cycle the Odin1, reconnect
  USB, and run preflight again.
- Stopping mapping does not save a map. Run `save-map.sh` while mapping is
  active and wait for the Odin, PCD, PGM, and YAML results.

The next hardware test must power-cycle the Odin1 and verify localization with
the same map pair. Later tests must cover sloped or uneven floor and the final
competition chassis footprint.

[odin-specifications]: https://manifoldtechltd.github.io/wiki/odin_series/odin1/14.%20Technical%20Specifications_.html
