# Use Foxglove with Odin1 Navigation

Foxglove can view the Odin1 ROS graph without running RViz on the Jetson.
Planning and navigation modes also accept one restricted map-frame goal topic.
The bridge is available only through an SSH tunnel.

## Start the Jetson

Run setup after checkout or after the Foxglove package version changes:

```bash
./scripts/setup.sh
```

Start the applicable mode with `--foxglove`. For safe path preview without
control output, run:

```bash
./scripts/run.sh planning \
  runtime/maps/room_nav_test_02/deployment.yaml --foxglove
```

Navigation accepts the same option. Navigation can publish `/cmd_vel`; follow
the navigation safety procedure before using that mode.

The host publishes container port 8765 only on Jetson `127.0.0.1`. The bridge
does not listen on the robot Wi-Fi interface.

## Connect the operator computer

Keep the Jetson command running. On the operator computer, open a second
terminal and start this tunnel:

```bash
ssh -N -L 8765:127.0.0.1:8765 USER@JETSON_ADDRESS
```

In Foxglove, select **Open connection**, select **Foxglove WebSocket**, and
use:

```text
ws://127.0.0.1:8765
```

Keep the SSH terminal open while Foxglove is connected.

## Make a visualization layout

Add a **3D** panel. Use `odom` as the display frame during mapping. Use `map`
after a saved map relocalizes in localization, planning, or navigation mode.
Enable the applicable topics:

| Topic | Purpose |
|---|---|
| `/map` | Saved occupancy map. |
| `/mapping/cloud_filtered` | Voxel-filtered, calibrated cloud used to build the live map. |
| `/mapping/occupancy` | Live occupancy during mapping. |
| `/robot/odometry` | Robot pose. |
| `/odin1/cloud_obstacles` | Filtered live obstacles. |
| `/global_costmap/costmap` | Planning costmap. |
| `/local_costmap/costmap` | Navigation costmap. |
| `/plan` | Current global path. |
| `/local_plan` | Current controller path. |
| `/mcu/cmd_vel_echo` | Command returned by the MCU. |
| `/mcu/bridge_healthy` | Fresh MCU command-echo status. |
| `/tf` and `/tf_static` | Frame transforms. |

For mapping verification, enable `/mapping/cloud_filtered` and
`/mapping/occupancy` together. Color the cloud by `z`, set its range to
`-0.05` through `0.50` meters, and use `odom` for both the fixed and display
frames. Low returns should lie on the grid plane; tall returns should align
with black occupied cells. The unfiltered raw and SLAM clouds remain hidden to
keep Wi-Fi and Jetson load bounded.

## Send a path or navigation goal

Goal input exists only in planning and navigation modes. In the 3D panel,
configure the **Publish pose** tool with:

```text
Topic: /foxglove/goal_pose
Schema: geometry_msgs/msg/PoseStamped
Frame: map
```

Click and drag on a known-free map cell. Planning mode computes and publishes
`/plan` but has no controller or velocity publisher. Navigation mode sends the
same pose to the standard Nav2 `NavigateToPose` action and can produce control
output.

The adapter rejects a pose outside `map`, a non-finite pose, or a non-normalized
quaternion. Wait for Odin1 relocalization before sending a goal.

## Security boundary

The bridge exports only the documented visualization topics. A client can
publish only `/foxglove/goal_pose`. Parameter access, services, assets,
velocity topics, raw clouds, and other client publications are disabled.

The WebSocket has no separate login. The SSH tunnel is its authentication and
encryption boundary. Do not publish port 8765 on a Wi-Fi interface.

## Stop

Press `Ctrl+C` in the Jetson mode terminal. Then press `Ctrl+C` in the SSH
tunnel terminal.

See [ADR 0026](../decisions/0026-restore-restricted-foxglove.md) for the
interface and safety decision.
