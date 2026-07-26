# Use the Odin1

Use this guide for Odin1 odometry and handheld mapping. These commands do not
start Nav2 or move a robot.

## Verified versions

The project pins `odin_ros_driver` `v0.13.0` at commit
`13aa528b1da581e2168ac858f8b144f0b4438a7a`.

A hardware test on 2026-07-24 reported:

```text
ROS driver: 0.13.0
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

Move the rig slowly after the ready message. Avoid rapid height or orientation
changes. A hardware test saw unbounded Odin odometry after a rapid height
change. A later slow height test was stable. The test did not prove the cause.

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

The save command first freezes and saves the voxel-filtered PCD. It then sends
`save_map=1` to the Odin driver. The driver generates the localization map on
the Odin1 and transfers it to the Jetson. Keep the mapping command and Odin1
connected. The driver allows up to 120 seconds for generation. The project
allows an additional 15 seconds for startup and file handling.

Wait for this result:

```text
Map transfer completed.
Odin map: .../runtime/maps/test_room/odin_map.bin
Map cloud: .../runtime/maps/test_room/source_cloud.pcd
```

Then stop mapping with `Ctrl+C`. The output directory also contains
`metadata.yaml`. These files are runtime data and stay outside Git.

The `.bin` and `.pcd` files record the same mapping session, but they have
different purposes. The Odin1 uses the proprietary `.bin` for localization.
RViz can show the `.pcd`. A later conversion step will use the PCD to create
the PGM and YAML occupancy map that Nav2 needs.

The team completed an Odin `.bin` transfer on 2026-07-25. A hardware PCD smoke
test saved 12,759 finite XYZ points. The complete paired save command still
needs one hardware test.

## View a recorded map cloud

Run this command from a Jetson desktop terminal:

```bash
./scripts/run.sh view-map test_room
```

The command starts RViz and publishes the saved PCD in the mapping session's
`odom` frame. It does not start the Odin1. Old map directories do not have a
PCD if they were saved before automatic recording was added.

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

Press `Ctrl+C` to stop. This command starts Odin localization only. It does not
start Nav2 or load an occupancy grid.

## Verified ROS interface

The team measured this interface on 2026-07-24. Rates are approximate.

| Topic | Mode | Rate | Frame data |
| --- | --- | ---: | --- |
| `/odin1/imu` | odometry | 400 Hz | `imu_link` |
| `/odin1/odometry` | both | 10.2 Hz | `odom` to `odin1_base_link` |
| `/odin1/odometry_highfreq` | odometry | 400 Hz | High-rate odometry |
| `/odin1/cloud_raw` | both | 8 to 10 Hz | `odin1_base_link` |
| `/odin1/cloud_slam` | mapping | 10.3 Hz | On-device SLAM cloud |
| `/tf` | both | 10.2 Hz | `odom -> odin1_base_link` |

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
  vendor executable can report heap corruption. A clean exit can also occur.
  Confirm that USB is free before you restart the driver.
- A 2026-07-25 test ended with a host USB disconnect and no automatic
  re-enumeration. The kernel log did not give a cause. If preflight reports
  that `2207:0019` is absent after shutdown, power-cycle the Odin1, reconnect
  USB, and run preflight again.
- Stopping mapping does not save a map. Run `save-map.sh` while mapping is
  active and wait for the `.bin` and `.pcd` results.

The next hardware test must create a new paired map, power-cycle the Odin1, and
verify the PCD and `map -> odom`.
