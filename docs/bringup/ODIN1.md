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

## Start mapping mode

Keep the Odin1 stationary. Then run on the host:

```bash
./scripts/run.sh mapping
```

This command sets Odin1 map mode `1`. It enables the SLAM cloud and creates
`runtime/maps/`. Move the rig slowly after the ready message.

To include RViz, use:

```bash
./scripts/run.sh mapping --visualize
```

Read the [RViz guide](../visualization/RVIZ.md) for display checks.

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
not tested map save or saved-map localization.

## Known driver limits

- `sendrgbcompressed=1` does not start compressed RGB by itself. The driver
  also requires `sendrgb`. The project keeps both values off.
- The non-root container cannot use real-time scheduling. The driver uses the
  normal scheduler. The measured stream rates were stable.
- `Ctrl+C` stops the streams and releases USB. During final shutdown, the
  vendor executable can report heap corruption. A clean exit can also occur.
  Confirm that USB is free before you restart the driver.
- Stopping mapping does not save a map. The project must send a save request
  while mapping is active. It must then wait for the `.bin` transfer. This
  command is not implemented.

The next task is to implement map save. Then test localization with the saved
map after a full restart.
