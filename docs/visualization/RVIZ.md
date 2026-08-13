# View Odin1 Mapping in RViz

RViz shows the live Odin1 map on the Jetson. The Odin1 builds the map. RViz
only displays ROS topics.

Last hardware test: 2026-08-12.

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
./scripts/run.sh mapping config/deployments/current_test_setup.yaml --visualize
```

The default view keeps the dense cloud queue at one frame. This prevents old
clouds from filling RViz memory. Enable the TF tree or costmaps only when you
need them. Planning mode does not publish a local costmap.

Do not enter the ROS container first. The script starts the container, driver,
mapping mode, and RViz.

Wait for this message:

```text
Device ready and streams activated
```

Move the rig slowly after this message. Press `Ctrl+C` in the terminal to stop
RViz and the driver.

The driver releases USB before it exits. Read the
[Odin1 guide](../bringup/ODIN1.md) for current shutdown test results.

## RViz displays

RViz uses `odom` as its fixed frame.

- **Ground Grid:** Shows scale and orientation.
- **TF Tree:** Shows vendor `odom`, `imu`, and `lidar` frames plus project
  `turret_link` and level `base_footprint`.
- **Nav2 Occupancy Map:** Shows the ray-traced grid during mapping and `/map`
  after a saved map is loaded.
- **Odin SLAM Cloud:** Shows `/odin1/cloud_slam`. It is on by default.
- **Odin Raw Cloud:** Shows `/odin1/cloud_raw`. It is off by default.
- **Nav2 Obstacle Cloud:** Shows `/odin1/cloud_obstacles` after robot, self,
  and floor removal. It is off by default.
- **Robot Planar Odometry:** Shows `/robot/odometry` with small level axes.
- **Live Global Costmap:** Shows the saved map with live obstacles and
  inflation. It is available in planning and navigation modes.
- **Live Local Costmap:** Shows the rolling obstacle map used by Controller
  Server. It is available in navigation mode.
- **Planned Path:** Shows the most recent Planner Server result on `/plan`.
- **Local Controller Plan:** Shows the DWB result on `/local_plan`.

Use the left mouse button to rotate the view. Use the middle button to move the
view. Use the wheel to zoom. Select an object and press `F` to focus on it.

## First mapping check

1. Keep the rig stationary until the ready message appears.
2. Make sure **Odin SLAM Cloud** has a green **OK** status.
3. Move the mounted test robot slowly around a small room.
4. Keep clear floor and one vertical barrier in the sensor view.
5. Move away from the start area so new rays can observe it.
6. Turn off **Odin SLAM Cloud** to inspect the occupancy grid.
7. Make sure observed floor is white and the barrier is black.
8. Make sure floor does not become black as the robot approaches it.
9. Make sure the 0.25 m to 0.75 m region directly ahead stays white.
10. Make sure no black strip touches the small lidar axes in a clear scene.
11. Look for duplicate or misaligned surfaces.
12. Turn on **Odin Raw Cloud** only if you need a comparison.
13. Press `Ctrl+C` to stop the session.

This procedure checks the live map only. It does not save the map. The small
red, green, and blue axes show the robot pose. Disable **Robot Planar
Odometry** if they hide the grid.

In mapping mode, the occupancy map colors mean:

- White: free space found by ray tracing.
- Black: occupied space.
- Gray: space with no observation.

The cell below the robot can stay gray while the padded body volume occludes
it. It must not become black on clear floor. View it from another pose before
you require it to become white. Ground endpoints clear their rays but do not
mark occupied cells. A black strip at the lidar axes indicates a fixed
near-field self-return. The project removes the two measured lobes before map
insertion.

The live costmap displays are not active in mapping mode. Ignore or disable
their warning status.

For terminal checks and fault isolation, use the
[OctoMap floor handoff](../agents/OCTOMAP_FLOOR_HANDOFF.md).

## Inspect a saved map

Save the map before you stop the mapping session. Then run:

```bash
./scripts/run.sh view-map runtime/maps/room_nav_test_02/deployment.yaml
```

The Odin1 is not required. The command starts Nav2 Map Server. RViz uses `map`
as its fixed frame. It shows `nav2_map.pgm` and the 5 cm voxel-filtered source
PCD together. Use the **Nav2 Occupancy Map** display to inspect occupied, free,
and unknown cells. Use **Odin SLAM Cloud** to compare the grid with its source.

## View saved-map localization

Place the Odin1 near its original path and orientation. Then run:

```bash
./scripts/run.sh localization runtime/maps/room_nav_test_02/deployment.yaml \
  --visualize
```

RViz uses `map` as its fixed frame. Before the Odin1 matches the saved map,
the occupancy map is visible, but live Odin data can report that the `map`
frame does not exist. This condition is normal. Wait for
`relocalization success!`. Then check that the TF display contains
the vendor Odin chain and the `odom -> base_footprint` project frame. Turn off
**Odin SLAM Cloud** to inspect only the occupancy map.

## View a planned path

Start planning mode with `--visualize`. Wait for Odin relocalization and
`Nav2 path preview is active.` Select **Nav2 Goal**. Click and drag on a free
costmap cell. RViz shows a green path on `/plan` and updates it at 1 Hz. Use
the **Navigation 2** panel to cancel the preview. You can also make a one-time
request with `plan-path.sh` as described in the
[planning guide](../navigation/PLANNING.md).

To capture a named mission point, keep the same sealed profile active in
planning mode. In another host terminal, run:

```bash
./scripts/set-mission-goal.sh \
  runtime/maps/room_nav_test_02/deployment.yaml objective
```

Select **2D Goal Pose**. Click and drag on a known-free cell. This tool stores
the checked pose in the sealed profile. It does not start a Nav2 action. Use
**Nav2 Goal** only for a path preview or navigation goal.

For a floor-filter check, enable **Odin Raw Cloud** and **Nav2 Obstacle Cloud**.
Floor points can be present in the raw cloud. They must not be present in the
obstacle cloud, and the cell at `base_footprint` must not become lethal on
clear floor.

## View standard navigation

Start navigation mode with `--visualize`. Wait for Odin relocalization and
`Nav2 navigation is active.` Select **Nav2 Goal**, then click and drag on a
free costmap cell. Do not use **2D Goal Pose** in this mode.

The green global path updates at 1 Hz. The orange local plan and rolling local
costmap update as Controller Server evaluates motion. Use the **Navigation 2**
panel to cancel the goal. See the [navigation guide](../navigation/NAVIGATION.md).

Navigation mode can publish `/cmd_vel`. The repository does not forward it to
a chassis.

The global and local costmap displays show warnings in mapping or localization
mode because those modes do not start Nav2 costmap servers. This condition is
normal. Disable these displays while you inspect a map.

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
