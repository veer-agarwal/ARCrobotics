# View Odin1 Mapping in RViz

RViz shows the live Odin1 map on the Jetson. The Odin1 builds the map. RViz
only displays ROS topics.

Last hardware test: 2026-08-09.

## First setup

Open a terminal on the Jetson desktop. Run:

```bash
cd ~/Documents/Controls_Odin1_Nav
./scripts/setup.sh
```

Reconnect the Odin1 if it was connected during setup.

## Start the view

Power the Odin1. Connect it with USB 3. Keep it stationary. Then run:

```bash
cd ~/Documents/Controls_Odin1_Nav
./scripts/run.sh mapping test_room --visualize
```

Do not enter the ROS container first. The script starts the container, driver,
mapping mode, and RViz.

Wait for this message:

```text
Device ready and streams activated
```

Move the rig slowly after this message. Press `Ctrl+C` in the terminal to stop
RViz and the driver.

The driver releases USB before it exits. The driver can then report a heap
error during final shutdown. This is a known vendor defect. Read the
[Odin1 guide](../bringup/ODIN1.md) for details.

## RViz displays

RViz uses `odom` as its fixed frame.

- **Ground Grid:** Shows scale and orientation.
- **TF Tree:** Shows `odom` and `odin1_base_link`.
- **Nav2 Occupancy Map:** Shows `/map` after a saved map is loaded. It has no
  data during live mapping.
- **Odin SLAM Cloud:** Shows `/odin1/cloud_slam`. It is on by default.
- **Odin Raw Cloud:** Shows `/odin1/cloud_raw`. It is off by default.
- **Odin Odometry:** Shows `/odin1/odometry` pose axes.

Use the left mouse button to rotate the view. Use the middle button to move the
view. Use the wheel to zoom. Select an object and press `F` to focus on it.

## First mapping check

1. Keep the rig stationary until the ready message appears.
2. Make sure **Odin SLAM Cloud** has a green **OK** status.
3. Walk slowly around a small room.
4. Keep walls and furniture in the sensor view.
5. Return to the start area.
6. Look for duplicate or misaligned surfaces.
7. Turn on **Odin Raw Cloud** only if you need a comparison.
8. Press `Ctrl+C` to stop the session.

This procedure checks the live map only. It does not save the map.

## Inspect a saved map

Save the map before you stop the mapping session. Then run:

```bash
./scripts/run.sh view-map test_room
```

The Odin1 is not required. The command starts Nav2 Map Server. RViz uses `map`
as its fixed frame. It shows `nav2_map.pgm` and the 5 cm voxel-filtered source
PCD together. Use the **Nav2 Occupancy Map** display to inspect occupied, free,
and unknown cells. Use **Odin SLAM Cloud** to compare the grid with its source.

## View saved-map localization

Place the Odin1 near its original path and orientation. Then run:

```bash
./scripts/run.sh localization test_room --visualize
```

RViz uses `map` as its fixed frame. Before the Odin1 matches the saved map,
the occupancy map is visible, but live Odin data can report that the `map`
frame does not exist. This condition is normal. Wait for
`relocalization success!`. Then check that the TF display contains
`map -> odom -> odin1_base_link`. Turn off **Odin SLAM Cloud** to inspect only
the occupancy map.

## Fault isolation

### The script reports no display

Run the command in a terminal on the Jetson desktop. A normal SSH session does
not have access to the Jetson display.

### RViz does not show the SLAM cloud

Check these RViz values:

1. Set **Global Options > Fixed Frame** to `odom`.
2. Set the SLAM cloud topic to `/odin1/cloud_slam`.
3. Set its reliability to **Best Effort**.
4. Make sure the driver printed the ready message.

Use mapping or localization mode. Odometry mode does not publish the SLAM
cloud.

### RViz is slow

Turn off **Odin Raw Cloud**. Close other GPU applications. Use RViz only for
development tests. Do not use it in the final headless robot process.

### X11 access

The script gives the current host user temporary access to X11. It removes the
access when the command stops. It does not give unrestricted X11 access.

The project does not configure remote RViz or remote ROS DDS.
