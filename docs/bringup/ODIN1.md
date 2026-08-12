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
`config/odin1_test_mount.yaml`. Do not move or rotate the Odin inside the mount.
Recalibrate the file and make new maps after a mount change.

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
keeps valid floor endpoints. OctoMap identifies those points as ground, uses
their rays to clear free space, and does not mark their endpoints occupied.
See [ADR 0015](../decisions/0015-use-a-calibrated-front-mount-and-planar-robot-frame.md)
and [ADR 0016](../decisions/0016-use-calibrated-octomap-ground-filtering.md).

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

Choose the map name before you start. Keep the Odin1 stationary. Then run on
the host:

```bash
./scripts/run.sh mapping test_room
```

This command sets Odin1 map mode `1`. It starts an automatic recorder for
`/odin1/cloud_slam`. The recorder keeps one XYZ sample per 5 cm voxel. It
stops at one million samples to limit memory use.

Move the mounted test robot slowly after the ready message. Keep it level. A
hardware test saw unbounded Odin odometry after a rapid height change. A later
slow height test was stable. The test did not prove the cause.

To include RViz, use:

```bash
./scripts/run.sh mapping test_room --visualize
```

Read the [RViz guide](../visualization/RVIZ.md) for display checks.

Keep the mapping command open. From a second Jetson host terminal, run:

```bash
./scripts/save-map.sh test_room
```

Use the same name in both commands. The name must contain only lowercase
letters, numbers, hyphens, and underscores. The commands refuse to overwrite
an existing map directory.

During mapping, the Odin1 does SLAM and publishes its pose and raw depth cloud.
The mapping prefilter removes non-finite returns, returns closer than 0.20 m,
the measured Odin self-return, and the padded test-robot volume. It keeps one
point per 0.075 m voxel in each frame and publishes at no more than 2.0 Hz.
This rate is for a slow mapping pass. The filter drops a frame if fewer than
100 points remain.

OctoMap transforms the filtered cloud into calibrated `turret_link` for ground
extraction. Floor points clear their observation rays but do not become
occupied endpoints. Other points can mark obstacles. OctoMap publishes a
non-latched internal grid. A project relay retains only the latest 2D grid on
`/mapping/occupancy` for RViz and Map Saver.

The save command freezes the diagnostic PCD and saves the occupancy grid as
PGM and YAML files. It then sends `save_map=1` to the Odin driver. The driver
generates its localization map on the Odin1 and transfers it to the Jetson.

Keep the mapping command and Odin1 connected. The driver allows up to 120
seconds for generation. The project allows an additional 15 seconds for
startup and file handling.

Wait for this result:

```text
Map transfer completed.
Odin map: .../runtime/maps/test_room/odin_map.bin
Map cloud: .../runtime/maps/test_room/source_cloud.pcd
Nav2 map: .../runtime/maps/test_room/nav2_map.yaml
```

Then stop mapping with `Ctrl+C`. The output directory also contains
`octomap_mapping.yaml`, `odin1_test_mount.yaml`, and `metadata.yaml`. These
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

The values remain provisional. Change `config/octomap_mapping.yaml` only after
a controlled map test. Each new map directory contains the mapping settings
and mount calibration that generated it. Recalibrate
`config/odin1_test_mount.yaml` and make new maps if the mount changes.

White cells must fill visible floor space. Black cells must follow walls and
obstacles. Gray cells must contain only unobserved space. The cell below the
robot can stay gray while the body occludes it. Observe that cell from another
pose before you require it to become white. Reject a map if the robot starts
in a black cell.

Older map builders either left visible floor unknown or marked it occupied.
Ground extraction also failed before the calibrated frame and per-frame input
filter were available. Repeated OctoMap bounding-box clearing then caused a
server crash. The current pipeline does not use those methods.

A 2026-08-09 live hardware sample had no occupied cell within 0.20 m of
`base_footprint`. The nearest occupied cell was approximately 0.201 m away at
the nearby barrier. The base cell was gray because the body occluded it. This
test verified one stationary sample. The 0.20 m input cutoff means it did not
independently verify ground rejection or a complete moving map.

The final live tuning run continued for more than two minutes. It produced an
effective 1.68 Hz and a median of approximately 3,794 points per frame. OctoMap
had zero queue drops and no RANSAC failures, TF errors, or repeated error
output. The retained occupancy grid reached Map Saver, and the save completed.

## Inspect a saved map

Run this command from a Jetson desktop terminal:

```bash
./scripts/run.sh view-map test_room
```

The command starts Nav2 Map Server and RViz. It shows the occupancy map and its
source PCD in the `map` frame. It does not start the Odin1. Old map directories
do not support this command if they do not contain both files.

## Localize in an Odin map

Stop mapping before localization. Put the Odin1 within approximately 1 m and
10 degrees of a position on the original mapping path. Use a distinctive part
of the room. Start the device stationary. Then run:

```bash
./scripts/run.sh localization test_room --visualize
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
driver publishes `map -> odom` only after a successful match. If the first
match fails, Manifold states that fallback SLAM continues and retries in the
background. Move the device slowly through a familiar area.

Do not use a stationary, single-view map as a relocalization acceptance test.
On 2026-08-09, the project made and loaded such a map without moving the
Odin1. Odometry and a 3,302-point SLAM cloud were live, but the device did not
report a match or publish `map -> odom` after more than two minutes. This test
does not distinguish between insufficient map coverage and a need for motion
during matching. Record a path through a distinctive area for the next test.

Nav2 Map Server loads the paired `nav2_map.yaml` and publishes `/map`. RViz
shows this occupancy map when visualization is enabled. The command does not
run AMCL because Odin supplies `map -> odom`. It also does not start Nav2
planning, control, or behavior servers.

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
`relocalization success!` and published a stable `map -> odom`. This test did
not include a full Odin1 power cycle.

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

The next hardware test must record a complete moving room or arena map. Verify
that floor stays free, vertical barriers stay occupied, and removed barriers
clear after new observations. Then power-cycle the Odin1 and verify
localization with the same map pair.

[odin-specifications]: https://manifoldtechltd.github.io/wiki/odin_series/odin1/14.%20Technical%20Specifications_.html
