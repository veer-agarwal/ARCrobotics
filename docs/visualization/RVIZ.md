# Viewing Odin1 Data in RViz

RViz is a ROS visualization client. It subscribes to the same topics as any
other ROS node; it does not perform SLAM or create the map. For this project,
the Odin continues doing odometry and mapping onboard while RViz renders its
point clouds, pose, and transform tree.

## Current support status

The Odin topics and transforms documented below are verified on the real
device. The repository's container is intentionally headless and does not
currently install `rviz2`, expose a desktop display, or use host networking.
The supported remote visualization path is now the scoped
[Foxglove bridge](FOXGLOVE.md), which does not require ROS on the operator PC.

Remote RViz networking has not yet been implemented or verified in this
repository. The networking prerequisite below must be completed before
expecting the workstation to discover the container.

## Why use a separate workstation?

Rendering large point clouds consumes GPU memory, RAM, and display resources
that the Jetson also needs for perception and navigation. A workstation gives
the operator a larger display and keeps the robot computer headless. It also
avoids forwarding X11 or Wayland sockets into the robot container.

Use the same ROS distribution and middleware implementation on both
computers. ROS does not guarantee communication across ROS distributions or
different DDS implementations.

## Prerequisites

On the visualization workstation:

1. Use Ubuntu 22.04.
2. Install ROS 2 Humble Desktop by following the official
   [Ubuntu package installation guide][humble-install]. The Desktop package
   includes RViz.
3. Connect the workstation and Jetson to the same trusted local network.
   Client isolation or a guest Wi-Fi network can block ROS discovery.
4. Keep the clocks on both computers synchronized.

On the Jetson:

1. Run the driver container with host networking so DDS can advertise
   reachable Jetson addresses. Docker bridge addresses are not normally
   reachable from another computer.
2. Set the same `ROS_DOMAIN_ID` in the driver container and workstation.
3. Keep `ROS_LOCALHOST_ONLY=0` on both computers.

Domain ID `42` is a reasonable project default, but it is only a namespace for
DDS traffic, not a security boundary. ROS nodes with the same domain ID can
discover each other when the network permits multicast.

The repository does not yet configure these networking values. Add and verify
them as a separate infrastructure change before treating remote RViz as a
supported entry point.

## Verify discovery before opening RViz

Start Odin mapping on the Jetson:

```bash
./scripts/run-odin-mapping.sh
```

On the workstation, open a new terminal:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
ros2 topic list
```

Do not open RViz until the workstation lists at least:

```text
/odin1/cloud_raw
/odin1/cloud_slam
/odin1/odometry
/tf
```

This command is the important diagnostic boundary: if the topics are missing,
the problem is ROS discovery or networking, not an RViz display setting.

## Configure RViz

Start RViz from the same workstation terminal so it inherits the ROS
environment:

```bash
rviz2
```

Make these changes in the RViz window:

1. Under **Global Options**, set **Fixed Frame** to `odom`.
2. Select **Add**, choose **By display type**, and add **TF**.
3. Add a **PointCloud2** display.
4. Set its **Topic** to `/odin1/cloud_slam` while mapping.
5. If the display reports a quality-of-service mismatch, change its
   **Reliability Policy** to **Best Effort**.
6. Add another **PointCloud2** display for `/odin1/cloud_raw` when inspecting
   the live depth sensor output.
7. Add an **Odometry** display and select `/odin1/odometry` to show the
   estimated pose and orientation.

The two point clouds serve different purposes:

- `/odin1/cloud_raw` is the current sensor observation in
  `odin1_base_link`.
- `/odin1/cloud_slam` is the Odin's mapping-mode cloud and should be used to
  inspect accumulated mapping behavior.

Start with point size around `0.01` metres. If RViz becomes sluggish, disable
the raw cloud, reduce the SLAM cloud history or decay time, and avoid displaying
both clouds simultaneously.

## What a healthy view should show

- The TF display contains `odom` with a moving child
  `odin1_base_link`.
- The Odin pose moves through `odom` as the handheld rig moves.
- The raw cloud moves with the sensor.
- In mapping mode, the SLAM cloud remains spatially consistent as the rig
  revisits previously observed areas.

The project has not yet defined the final `base_link` or turret mounting
transform. Use the verified `odom` fixed frame during handheld testing rather
than inventing a transform that has not been measured.

## Troubleshooting

### No Odin topics on the workstation

- Confirm both terminals use ROS 2 Humble.
- Compare `echo "$ROS_DOMAIN_ID"` on both computers.
- Confirm `ROS_LOCALHOST_ONLY` is unset or `0`.
- Confirm the driver container uses host networking.
- Check whether the Wi-Fi access point, VPN, or firewall blocks multicast or
  peer-to-peer UDP traffic.
- Run `ros2 daemon stop` and then repeat `ros2 topic list` after changing ROS
  networking variables.

### Topics exist but the cloud is blank

- Set RViz's fixed frame to `odom`.
- Check the PointCloud2 display's status message.
- Try **Best Effort** reliability.
- Confirm `/odin1/cloud_slam` is producing data with:

  ```bash
  ros2 topic hz /odin1/cloud_slam
  ```

- Use `./scripts/run-odin-mapping.sh`; the SLAM cloud was not observed in
  odometry mode.

### TF errors

Confirm that the workstation receives `/tf` and that the driver still
publishes `odom -> odin1_base_link`:

```bash
ros2 run tf2_ros tf2_echo odom odin1_base_link
```

A point cloud cannot be rendered in `odom` if RViz cannot obtain the transform
from the cloud's frame at the message timestamp.

[humble-install]: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html
