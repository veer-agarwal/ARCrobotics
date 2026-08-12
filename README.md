# Controls Odin1 Nav

ROS 2 mapping, localization, and Nav2 navigation for Jetson Orin Nano and
Manifold Tech Odin1.

Run all commands on the Jetson host from the repository root.

## Set up

On a new Jetson, follow [New Jetson setup](docs/bringup/NEW_JETSON.md). Then:

```bash
./scripts/setup.sh
./scripts/preflight.sh
```

Keep the Odin in the calibrated [front test mount](docs/bringup/ODIN1.md#test-mount-and-frames).
For a new robot or mount, calibrate the Odin position and orientation relative
to `turret_link`. Update
[`odin1_test_mount.yaml`](ros_ws/src/ultraviolet_odin1_nav/config/odin1_test_mount.yaml),
then make new maps. Do not reuse the test-mount values on another robot.

## Floor mapping

The problem was not sensor tilt. The Odin is elevated above the ground, and
early mapping inserted its floor returns as occupied points. The floor then
became black obstacle cells. The project now checks point height relative to
the calibrated ground plane in `turret_link`. Floor rays clear visible space
but do not mark the floor as occupied. The filters also remove returns from
the robot body and the Odin's 0.20 m blind zone.

## Map

```bash
./scripts/run.sh mapping test_room --visualize
```

In a second terminal:

```bash
./scripts/save-map.sh test_room
```

Wait for `Map transfer completed`. Stop mapping with `Ctrl+C`. View the map:

```bash
./scripts/run.sh view-map test_room
```

## Navigate

```bash
./scripts/run.sh navigation test_room --visualize
```

Wait for `relocalization success!` and `Nav2 navigation is active.` Select
**Nav2 Goal** in RViz. Click and drag on a free cell. The goal stays active,
and Nav2 updates the path as live obstacles change.

Navigation mode publishes `/cmd_vel`. This repository does not connect that
topic to a chassis. Read the [navigation guide](docs/navigation/NAVIGATION.md)
before you add a chassis interface.

For a dynamic path-only test that cannot publish velocity commands:

```bash
./scripts/run.sh planning test_room --visualize
```

Wait for `relocalization success!` and `Nav2 path preview is active.` Select
**Nav2 Goal** in RViz. The goal stays active, and the path updates at 1 Hz as
live obstacles change. Cancel the goal in the **Navigation 2** panel.

For one path request from a second terminal, enter a map-frame goal in metres
and optional yaw in degrees:

```bash
./scripts/plan-path.sh X Y [YAW_DEGREES]
```

RViz shows the live costmap and the latest path on `/plan`. Stop planning with
`Ctrl+C`.

To localize without planning:

```bash
./scripts/run.sh localization test_room --visualize
```

## Apply changes

```bash
./scripts/build.sh
```

Run `./scripts/setup.sh` after an image change. See
[Odin1](docs/bringup/ODIN1.md) or [RViz](docs/visualization/RVIZ.md) for
diagnostics.
