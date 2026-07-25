# Odin1 Bring-up

This guide covers the headless ROS 2 hardware driver only. It does not start
mapping, Nav2, or robot motion.

## Known compatibility requirement

The repository pins `odin_ros_driver` `v0.13.0`. Manifold documents that
driver as supporting Odin firmware `v0.13.1`.

The connected Odin completed a real driver and updater handshake on
2026-07-24 and reported:

```text
SoC application: 0.8.1
Installed firmware: 0.8.0
Daemon: 0.6.0
MCU: 1.5.2
Kernel: 4.8.0
```

Driver `v0.13.0` rejects that firmware before starting data streams.

### Firmware 0.13.1 upgrade blocker

The official release archive
`odin1_firmware_update_pack_0.13.1_20260709_release.zip` was downloaded from
Manifold's wiki. Its locally calculated SHA-256 is:

```text
fa14250093d169b112b225fdd2a73dd401c5126d79597f0c3694df7fa6ff6d9a
```

The bundled manual assigns updater `0.4.9` to devices running firmware
`0.12.4` or earlier. Two clean attempts with
`odin1_firmware_update_tool_0.4.9_aarch64`, each following a physical power
cycle, behaved identically:

1. the updater identified firmware `0.8.0` / SoC `0.8.1`;
2. the main 0.13.1 image transferred to 100%;
3. the device rejected the start of the required
   `/userdata/slam/db.bin` transfer; and
4. the updater exited before commit and explicitly reported that no change
   was made.

Updater `0.5.0_aarch64` was also exercised as a version-check diagnostic. It
correctly refused the device without transferring data because `0.5.0`
supports only firmware `0.13.0` and later.

Do not repeat either attempt or remove `db.bin` / `feat.yml` from the vendor
package. Send the complete result to Manifold support and request the patch or
approved intermediate upgrade path for firmware `0.8.0`.

Firmware packages, updater binaries, device serial numbers, calibration, and
logs must remain outside Git.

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

## Start the driver

Confirm the Odin is stationary, powered, and connected over USB 3. Then run on
the Jetson host:

```bash
./scripts/run-odin.sh
```

Stop the foreground driver with `Ctrl+C`.

The project launch file starts only Manifold's `host_sdk_sample` executable
using odometry mode. It does not start RViz or Manifold's host-side demo
processors, and it disables recording and device-status logs.

Do not expect this launch to stream data until the firmware blocker above has
been resolved.

## Initial verification

With the driver running, open a second host terminal:

```bash
sudo docker compose exec ros ros2 topic list
```

When the development service was started with `compose run`, identify that
container with `sudo docker ps` and use its name with `sudo docker exec`
instead. Verify actual topic and frame names from runtime output; do not rely
solely on Manifold's topic table because published names have changed between
driver releases.
