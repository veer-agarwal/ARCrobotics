# Inspecting Odin1 Mapping Locally in RViz

RViz is the simplest supported way to inspect Odin mapping while working
directly at the Jetson. The Odin still performs mapping onboard; RViz only
subscribes to and renders its ROS topics.

The project launcher starts the Odin in mapping mode and opens RViz with a
preconfigured mapping view. You do not need to start a container or configure
RViz by hand.

## First-time initialization

Run these commands in a terminal on the Jetson host, from the graphical
desktop:

```bash
cd ~/Documents/Controls_Odin1_Nav
./scripts/install-odin-udev.sh
./scripts/build-image.sh
./scripts/import-dependencies.sh
./scripts/build-workspace.sh
```

The udev command is a one-time host setup. If it installs the rule while the
Odin is already connected, unplug and reconnect the Odin before continuing.
The other commands build the container, import the pinned vendor driver, apply
the project compatibility patch, and build the ROS workspace.

Repeat the image build only after `docker/Dockerfile` or image dependencies
change. Repeat the dependency import after the pinned dependency or its patch
changes. Repeat the workspace build after ROS package code, launch files, or
configuration changes.

## Start a mapping session

Power and connect the Odin over USB 3, keep it stationary during startup, and
run on the Jetson host:

```bash
cd ~/Documents/Controls_Odin1_Nav
./scripts/run-odin-rviz.sh
```

Do not first enter the development container. The wrapper starts the container,
Odin mapping, and RViz together. It must be launched from a Jetson graphical
desktop terminal because RViz needs the active X11 display.

Wait for the terminal to report:

```text
Device ready and streams activated
```

RViz should already be open. Move the handheld rig slowly after that message.
Press `Ctrl+C` in the launch terminal to stop the driver, close RViz, release
the USB device, and remove the temporary container.

## What the saved view shows

The RViz fixed frame is `odom`, matching the currently verified handheld TF
tree.

- **Ground Grid** is a stationary scale and orientation reference.
- **TF Tree** shows the relationship between `odom` and
  `odin1_base_link`.
- **Odin SLAM Cloud** displays `/odin1/cloud_slam` and is enabled by default.
  Use it to assess the mapping result.
- **Odin Raw Cloud** displays the current `/odin1/cloud_raw` observation and
  is disabled by default to reduce rendering load. Select its checkbox in the
  Displays panel when you need to compare raw sensor data.
- **Odin Odometry** shows the pose axes from `/odin1/odometry`.

Use the left mouse button to rotate the camera, the middle mouse button to pan,
and the scroll wheel to zoom. Press `F` while the mouse is over a selected
object to focus the camera on it.

## A useful first mapping test

1. Leave the rig stationary until the device-ready message appears.
2. Confirm that **Odin SLAM Cloud** has a green **OK** status in the Displays
   panel.
3. Walk slowly around a small room while keeping nearby walls and furniture in
   view.
4. Return to the starting area and inspect whether previously observed
   surfaces align rather than appearing as duplicated walls.
5. Briefly enable **Odin Raw Cloud** if you need to distinguish the current
   observation from the mapping cloud.
6. Stop the session with `Ctrl+C`.

This checks the live mapping view only. Saving a map and relocalizing from a
saved map are separate, not-yet-verified milestones.

## Troubleshooting

### The wrapper says no graphical display is available

Run it in a terminal opened from the Jetson desktop. A plain SSH session does
not normally have access to the Jetson's display.

### RViz opens but the cloud is blank

In the Displays panel:

1. Confirm **Global Options > Fixed Frame** is `odom`.
2. Expand **Odin SLAM Cloud** and read its status message.
3. Confirm its topic is `/odin1/cloud_slam`.
4. Confirm its reliability policy is **Best Effort**.
5. Confirm the terminal reported that the Odin was ready.

Mapping mode is required for the SLAM cloud. The lower-overhead
`run-odin.sh` odometry command does not produce this stream.

### RViz becomes sluggish

Leave **Odin Raw Cloud** disabled, close other GPU-heavy desktop applications,
and display only the SLAM cloud. RViz is a development diagnostic and is not
intended to run during the final headless robot workload.

### X11 access and cleanup

The wrapper grants the current host user access to the active X11 display
while the container is running. Its exit handler revokes that access when the
session ends, including after `Ctrl+C`. It does not grant unrestricted X
server access.

## Remote visualization

RViz in this guide runs locally on the Jetson. For a separate computer on the
same trusted network, use the supported
[Foxglove mapping workflow](FOXGLOVE.md). Direct remote RViz over ROS DDS is
not currently configured.
