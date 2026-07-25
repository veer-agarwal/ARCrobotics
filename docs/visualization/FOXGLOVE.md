# View Odin1 Mapping in Foxglove

This is the recommended remote visualization path for the handheld Odin1
mapping milestone. The Odin performs SLAM onboard, the ROS driver publishes
the results, and `foxglove_bridge` makes selected ROS topics available to a
separate PC through one WebSocket connection.

The PC does not need ROS, Docker, or a matching DDS implementation. It needs
only Foxglove and network access to TCP port `8765` on the Jetson.

## What is verified

The following path was verified on the Jetson and real Odin1 on 2026-07-24:

```text
Odin mapping mode
  -> ROS 2 topics and TF
  -> foxglove_bridge 3.4.2
  -> Docker-published TCP port 8765
  -> successful Foxglove WebSocket handshake on the Jetson host
```

During that check, `/odin1/cloud_slam` remained active at approximately
10.3 Hz. Connecting from the separate operator PC is the remaining
network-specific check.

## One-time setup on the Jetson

From the repository root, build the updated image and workspace:

```bash
./scripts/build-image.sh
./scripts/import-dependencies.sh
./scripts/build-workspace.sh
```

The image build installs the ROS 2 Humble Foxglove bridge. The workspace build
installs the project launch file that starts mapping and the bridge together.
You only need to rebuild after pulling changes that affect the image or ROS
workspace.

## Start mapping and streaming

Make sure the Odin is powered, stationary, and connected over USB 3. From the
repository root on the Jetson, run:

```bash
./scripts/run-odin-foxglove.sh
```

This one command:

1. starts the Odin in onboard mapping mode `1`;
2. enables odometry, TF, raw point cloud, and SLAM cloud output;
3. starts a read-only Foxglove bridge on container port `8765`; and
4. publishes that port on the Jetson's network interfaces.

Wait for both of these messages before moving the handheld rig:

```text
Server listening on port 8765
Device ready and streams activated
```

Leave this terminal running. Stop the session with `Ctrl+C`.

## Find the Jetson's address

In a second Jetson terminal, run:

```bash
hostname -I
```

Choose the address belonging to the same Ethernet or Wi-Fi network as the
operator PC. Do not use a Docker address beginning with `172.` unless the PC
is deliberately routed into that Docker network.

For example, if the Jetson's LAN address is `192.168.1.50`, the Foxglove URL
is:

```text
ws://192.168.1.50:8765
```

The address can change after reconnecting to a network unless the router or
Jetson has a stable address reservation.

## Connect from the separate PC

1. Install or open [Foxglove][foxglove].
2. Put the PC on the same trusted local network as the Jetson.
3. Select **Open connection**.
4. Select **Foxglove WebSocket**.
5. Enter `ws://JETSON_IP:8765`, replacing `JETSON_IP` with the address found
   above.
6. Select **Open**.

The Foxglove bridge protocol is the intended connection type. Do not select
Rosbridge, ROS 1, or a local file source.

## Configure the mapping view

Open a **3D** panel. In its settings:

1. Set **Fixed frame** to `odom`.
2. Set **Display frame** to `odom` for a stationary world view, or
   `odin1_base_link` if you want the camera to follow the sensor.
3. Enable `/odin1/cloud_slam`.
4. Confirm that transforms from `/tf` are available.
5. Optionally enable `/odin1/cloud_raw` to compare the current depth
   observation with the SLAM output.

For room mapping, start with only `/odin1/cloud_slam` enabled. The raw and
SLAM clouds are both high-bandwidth PointCloud2 streams, so displaying both
can consume substantial Wi-Fi bandwidth and PC rendering resources.

Useful additional panels are:

- **Raw Messages** on `/odin1/odometry` to inspect pose and velocity;
- **Plot** on selected IMU or odometry fields; and
- a second **3D** panel for `/odin1/cloud_raw` when diagnosing sensor returns.

Foxglove requires a transform path from each point cloud's frame to the
selected fixed frame at the cloud timestamp. The verified mapping tree
contains `odom -> odin1_base_link`.

## Recommended handheld mapping procedure

1. Start the command and wait for the device-ready message.
2. Connect Foxglove and confirm the SLAM cloud is visible while stationary.
3. Move slowly and smoothly through the room.
4. Keep features in view and avoid immediately pointing the sensor at a blank,
   close wall.
5. Complete loops by revisiting previously observed areas.
6. Watch whether the SLAM cloud remains spatially aligned when revisiting
   those areas.
7. Return near the starting location before saving the map.

This procedure only builds and visualizes the onboard map. Map saving is the
next bring-up step and is not yet automated by this wrapper.

## Security boundary

The bridge listens on all Jetson interfaces using an unencrypted `ws://`
connection. Use it only on a trusted local network, and do not forward port
`8765` from a router to the internet.

The project launch limits the bridge to:

- `/odin1/*`;
- `/tf`; and
- `/tf_static`.

Client topic publishing, ROS services, parameters, and asset retrieval are
disabled. Foxglove can inspect the connection graph but cannot command the
robot through this bridge configuration.

## Troubleshooting

### Foxglove cannot connect

On the Jetson, confirm the host port is listening:

```bash
ss -ltn '( sport = :8765 )'
```

You should see `0.0.0.0:8765` and possibly `[::]:8765`. If nothing is
listening, confirm that the mapping command is still running and that its log
contains `Server listening on port 8765`.

Then check:

- both computers are on the same non-guest network;
- the URL uses the Jetson's current LAN address;
- no VPN is replacing or blocking the local route;
- the Jetson firewall allows inbound TCP `8765`; and
- another container or process is not already using port `8765`.

Do not disable the entire firewall as a first fix. Add a narrow trusted-LAN
rule only if the firewall is confirmed to be the blocker.

### Foxglove connects but no Odin topics appear

Confirm the launch terminal reached `Device ready and streams activated`.
If the bridge started but the Odin did not, inspect the earlier log messages
for USB, firmware, or device-busy errors.

### Topics appear but the SLAM cloud is blank

- Confirm the topic is `/odin1/cloud_slam`.
- Confirm the launch log reports `Custom map mode: 1`.
- Set the 3D fixed frame to `odom`.
- Confirm `/tf` is enabled and contains `odom -> odin1_base_link`.
- Temporarily enable `/odin1/cloud_raw` to distinguish SLAM output from sensor
  data availability.

### Visualization is slow

- Disable `/odin1/cloud_raw`.
- Use wired Ethernet when possible.
- Reduce point size or point-cloud history in the 3D panel.
- Close unused plots and raw-message panels.
- Avoid subscribing to the 400 Hz IMU or high-frequency odometry unless they
  are needed for a specific diagnostic.

[foxglove]: https://docs.foxglove.dev/docs/getting-started/frameworks/ros2
