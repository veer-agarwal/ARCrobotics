# Odin1 Bring-up

This guide covers headless odometry and handheld mapping with the Odin1. It
does not start Nav2 or command any robot motion.

## Verified compatibility

The repository pins `odin_ros_driver` `v0.13.0` at commit
`13aa528b1da581e2168ac858f8b144f0b4438a7a`. After a support-assisted
intermediate firmware upgrade, a live handshake on 2026-07-24 reported:

```text
ROS driver: 0.13.0
SoC: 0.13.1
Daemon: 0.6.1
SLAM: 0.12.1
Kernel: 5.10.209
MCU: 1.5.2
USB: 3.2
```

The old device could not jump directly from firmware `0.8.0` to `0.13.1`;
Manifold support was required to provide the correct intermediate path. Do not
repeat that direct upgrade or improvise a different firmware sequence.

Firmware packages, updater binaries, device serial numbers, retrieved
calibration, device logs, and maps must remain outside Git.

## One-time host setup

Run on the Jetson host:

```bash
./scripts/install-odin-udev.sh
```

The rule grants userspace access only to USB device `2207:0019`. Disconnect
and reconnect the Odin if the existing device node does not pick up the rule.

## Reproduce the workspace

Run on the Jetson host:

```bash
./scripts/build-image.sh
./scripts/import-dependencies.sh
./scripts/build-workspace.sh
```

The dependency manifest pins the exact vendor revision. Imported vendor source
and generated colcon directories are intentionally excluded from Git.

The workspace build is serialized because parallel compilation of the
PCL-heavy driver can put unnecessary memory pressure on the 8 GB Jetson.

The vendor ROS 2 launch API exposes a `config_file` parameter, but its
executable ignored that parameter and always opened the vendor source-tree
default. The import wrapper applies
`ros_ws/patches/odin_ros_driver/0001-honor-ros2-config-file.patch` so the
project's installed or source-tree configuration is actually used. Patch
application is idempotent: repeated imports do not apply it twice.

## Start odometry mode

Confirm the Odin is stationary, powered, and connected over USB 3. Then run on
the Jetson host:

```bash
./scripts/run-odin.sh
```

Stop the foreground driver with `Ctrl+C`.

The project launch file starts only Manifold's `host_sdk_sample` executable
using odometry mode. It does not start RViz or Manifold's host-side demo
processors, and it disables recording and device-status logs.

## Start mapping mode

Keep the Odin stationary during startup, then run on the Jetson host:

```bash
./scripts/run-odin-mapping.sh
```

This uses the same headless driver with onboard map mode `1`, enables the SLAM
cloud, and creates the ignored host directory `runtime/maps/` for future map
output. Once the driver reports that the device is ready, the handheld rig can
be moved slowly through a small test area.

## Verified ROS interface

The following output was measured from the real device in the container on
2026-07-24. Rates are approximate and should be treated as a health baseline,
not a hard API guarantee.

| Topic | Observed mode | Approximate rate | Observed frame contract |
| --- | --- | ---: | --- |
| `/odin1/imu` | odometry | 400 Hz | `imu_link` |
| `/odin1/odometry` | both | 10.2 Hz | `odom` to `odin1_base_link` |
| `/odin1/odometry_highfreq` | odometry | 400 Hz | high-rate odometry |
| `/odin1/cloud_raw` | both | 8–10 Hz | `odin1_base_link` |
| `/odin1/cloud_slam` | mapping | 10.3 Hz | onboard mapping cloud |
| `/tf` | both | 10.2 Hz | `odom -> odin1_base_link` |

The SLAM cloud was not observed in mode `0`; it became active after the device
accepted mapping mode `1`. Map file creation and saved-map relocalization have
not yet been verified.

To inspect these streams directly on the Jetson, follow the supported
[local RViz mapping guide](../visualization/RVIZ.md). It starts mapping and a
preconfigured diagnostic view with one host-side command. For a separate
computer on the same trusted network, use the
[Foxglove mapping guide](../visualization/FOXGLOVE.md).

## Known driver behavior

- The vendor driver ties RGB transport and decoding to `sendrgb`.
  `sendrgbcompressed=1` does not independently enable a compressed-only
  stream in this revision. Both RGB flags remain off for low-overhead
  headless bring-up.
- The driver cannot obtain real-time scheduling from the current non-root
  container user and falls back to the normal scheduler. Core streams still
  met the rates above, so adding broad container privileges is not justified
  at this stage.
- Earlier `Ctrl+C` tests sometimes stopped all streams and released USB before
  the vendor executable reported heap corruption during final SDK teardown.
  The local RViz verification run exited cleanly without reproducing that
  abort. Treat any future occurrence as an upstream shutdown defect and
  confirm that USB was released before restarting.

The next bring-up step is to map a small room, deliberately save the onboard
map, inspect the resulting files outside Git, and then test relocalization
after a full restart.
