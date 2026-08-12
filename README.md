# Controls Odin1 Nav

ROS 2 Humble mapping, localization, path planning, and navigation for an
NVIDIA Jetson Orin Nano and a Manifold Tech Odin1.

Run all commands on the Jetson host from the repository root. The scripts
start the required Docker containers.

## Quick start

For a new Jetson, first follow [New Jetson setup](docs/bringup/NEW_JETSON.md).
Then connect the Odin and run:

```bash
./scripts/setup.sh
./scripts/preflight.sh --probe-odin
```

Make and save a map:

```bash
./scripts/run.sh mapping test_room --visualize
```

Keep mapping open. In a second terminal, run:

```bash
./scripts/save-map.sh test_room
```

Wait for `Map transfer completed.` Then stop mapping with `Ctrl+C`.

Preview a path without motion commands:

```bash
./scripts/run.sh planning test_room --visualize
```

Wait for `relocalization success!` and `Nav2 path preview is active.` If the
Odin does not match while stationary, move it a short distance through a
familiar area. In RViz, select **Nav2 Goal**. Click and drag on a free cell.
Cancel the goal in the **Navigation 2** panel.

## System responsibilities

The system uses two ROS packages with different jobs.

### Manifold package: `odin_ros_driver`

The pinned Manifold driver communicates with the Odin. The Odin does the
sensor processing and SLAM. The driver publishes:

- raw and registered point clouds;
- IMU and odometry data;
- the Odin TF frames;
- the saved-map localization transform; and
- the command interface that saves and loads the Odin map.

The Odin saves `odin_map.bin`. It uses this file for relocalization.

### Project package: `ultraviolet_odin1_nav`

The project package adapts the Odin data for a robot and for Nav2. It:

- launches each supported operating mode;
- applies the measured Odin-to-robot mount transform;
- creates level, yaw-only robot odometry on `/robot/odometry`;
- removes invalid, blind-zone, self, body, and floor obstacle returns;
- sends a filtered cloud to the calibrated project OctoMap Server;
- splits live depth into obstacle-marking and free-space-clearing clouds;
- restamps the obstacle cloud for Nav2 Collision Monitor;
- records the registered SLAM cloud as a PCD file;
- retains the live 2D occupancy grid for RViz and Map Saver;
- starts Nav2 localization, planning, or navigation components; and
- supplies the RViz configuration, behavior trees, and helper scripts.

The project does not replace the Odin SLAM algorithm or Nav2. It extends the
standard OctoMap Server only to classify the calibrated floor without a
per-frame plane fit. It does not publish a `LaserScan`.

## Data flow

Mapping uses the raw cloud to make the 2D map that Nav2 requires:

```text
/odin1/cloud_raw                         Manifold driver
  -> /mapping/cloud_filtered             project filter
  -> calibrated OctoMap Server           project extension of ROS OctoMap
  -> /mapping/occupancy_volatile         live 2D projection
  -> /mapping/occupancy                  project durability relay
  -> nav2_map.pgm + nav2_map.yaml        Nav2 Map Saver
```

The mapping session also saves two other products:

```text
Odin internal map       -> odin_map.bin       Odin relocalization
/odin1/cloud_slam       -> source_cloud.pcd   3D inspection
```

Planning and navigation use the live raw cloud independently of the saved
map:

```text
/odin1/cloud_raw
  -> /odin1/cloud_obstacles   marks live obstacles in Nav2 costmaps
  -> /odin1/cloud_clearing    clears visible free space in Nav2 costmaps
```

## Mount, frames, and floor filtering

Keep the Odin in the calibrated
[front test mount](docs/bringup/ODIN1.md#test-mount-and-frames). The current
test robot is a 0.3048 m square. The Odin is at its front center and is
elevated above the floor.

For a new robot or mount, measure the Odin position and orientation relative
to `turret_link`. Update
[`odin1_test_mount.yaml`](ros_ws/src/ultraviolet_odin1_nav/config/odin1_test_mount.yaml),
update the robot footprint, and make new maps. Do not reuse this test mount's
values on another robot. Keep robot parts out of the Odin's first 0.20 m of
front field of view.

The stock OctoMap plane fit did not find the floor in some real Odin frames.
It then marked floor samples as obstacles, so clear floor became black. The
project now transforms each point into calibrated `turret_link` and classifies
it directly by height. Points from -0.04 m through +0.04 m clear their rays and
endpoints. Points above +0.04 m through +0.50 m can mark obstacles. Live Nav2
costmaps use the same 0.04 m boundary with separate marking and clearing
clouds. Two stable lidar-frame self-return lobes are also removed before
mapping and Nav2. Revalidate these boxes after an Odin module or mount change.

The pinned driver and project publish this TF tree:

```text
odom                                  Manifold
├── map                               Manifold, after relocalization
├── imu                               Manifold
│   ├── lidar                         Manifold
│   └── turret_link                   project, static mount calibration
└── base_footprint                    project, level yaw-only robot pose
```

The driver's localization edge is `odom -> map`. TF consumers can request its
inverse, so Nav2 can transform between `map` and `base_footprint`. The project
does not publish a second `map`/`odom` transform.

## Command reference

`MAP_NAME` must contain 1 to 64 lowercase letters, numbers, hyphens, or
underscores. Its first character must be a letter or number. Mapping never
overwrites an existing map directory.

| Command | Purpose |
|---|---|
| `./scripts/setup.sh` | Install the Odin USB rule, build the image for the host UID/GID, import and patch the pinned driver, and build the ROS workspace. |
| `./scripts/preflight.sh` | Check the Jetson, Docker, NVIDIA runtime, ROS workspace, driver, USB connection, permissions, RViz display, and staged firmware files. |
| `./scripts/preflight.sh --probe-odin` | Run preflight and briefly open the Odin in odometry mode. This does not change firmware. |
| `./scripts/build.sh` | Rebuild the driver and project ROS packages. This does not rebuild the Docker image. |
| `./scripts/run.sh odometry` | Start the Odin driver and robot frames without mapping or Nav2. |
| `./scripts/run.sh mapping MAP_NAME [--visualize]` | Start Odin mapping, PCD recording, live occupancy mapping, and optional RViz. |
| `./scripts/save-map.sh MAP_NAME` | Save the active named mapping session. Run it in a second terminal. |
| `./scripts/run.sh view-map MAP_NAME` | View a saved PCD and occupancy map without the Odin. |
| `./scripts/run.sh localization MAP_NAME [--visualize]` | Load the paired Odin and Nav2 maps without starting Nav2 planning. |
| `./scripts/run.sh planning MAP_NAME [--visualize]` | Start persistent Nav2 Goal path preview without controllers or velocity output. |
| `./scripts/plan-path.sh X Y [YAW_DEGREES]` | Request one path to a map-frame pose while planning mode runs. |
| `./scripts/run.sh navigation MAP_NAME [--visualize]` | Start standard Nav2 planning, control, recovery, smoothing, and collision monitoring. |

Use `--visualize` only from the Jetson desktop. Omit it for a headless or SSH
session.

## Operating workflows

### Mapping

Terminal 1:

```bash
./scripts/run.sh mapping arena_01 --visualize
```

Wait for `Device ready and streams activated` and `Custom map mode: 1`. Move
the mounted robot slowly. Keep it level. Observe the full desired start area
and enough free space around the complete robot footprint.

Terminal 2:

```bash
./scripts/save-map.sh arena_01
```

Do not stop Terminal 1 until the save reports `Map transfer completed.`

### Offline map view

```bash
./scripts/run.sh view-map arena_01
```

This mode needs the saved `source_cloud.pcd` and `nav2_map.yaml`. It does not
need the Odin.

### Localization only

```bash
./scripts/run.sh localization arena_01 --visualize
```

Wait for `relocalization success!`. If the Odin does not match while
stationary, move it a short distance through a familiar area.

### Dynamic path preview without movement

```bash
./scripts/run.sh planning arena_01 --visualize
```

After relocalization and activation, use **Nav2 Goal** in RViz. Planning mode
updates `/plan` at 1 Hz as the live obstacle costmap changes. It starts no
controller, recovery behavior, velocity smoother, collision monitor, or
velocity publisher. It cannot command the robot.

For one path request, keep planning mode open and run this in a second
terminal:

```bash
./scripts/plan-path.sh 0.50 0.00 0
```

`X` and `Y` are map-frame metres. Yaw is optional and is in degrees.

### Standard Nav2 navigation

```bash
./scripts/run.sh navigation arena_01 --visualize
```

After relocalization and activation, use **Nav2 Goal** in RViz. This mode
starts the Nav2 controller and can publish this command chain:

```text
/cmd_vel_nav -> /cmd_vel_smoothed -> /cmd_vel
```

This repository does not forward `/cmd_vel` to a chassis. Do not add that
connection until the team measures the final robot, verifies its kinematics,
and completes a movement safety review. Read the
[navigation guide](docs/navigation/NAVIGATION.md) first.

## Path-preview behavior tree

Planning mode accepts a normal Nav2 `NavigateToPose` goal but replaces the
motion behavior tree with this no-motion tree:

```text
PipelineSequence
├── RateController (1 Hz)
│   └── ForceSuccess
│       └── ComputePathToPose (GridBased)
└── KeepRunningUntilFailure
    └── AlwaysSuccess
```

`ComputePathToPose` publishes each valid path on `/plan`. `ForceSuccess` keeps
the tree alive when no path is available, so it tries again on the next cycle.
The last branch keeps the action active until you cancel it. There is no
`FollowPath`, so this tree cannot produce velocity commands.

RViz can keep the last valid `/plan` visible after a later replan fails. Check
the planner terminal before you treat a displayed path as current.
`NavigateThroughPoses` is not supported in planning mode.

Navigation mode uses Nav2's standard `NavigateToPose` tree. It computes and
updates a global path, follows the path with DWB, and can run recovery actions.

## Important ROS interfaces

| Interface | Type | Owner and purpose |
|---|---|---|
| `/odin1/cloud_raw` | `sensor_msgs/msg/PointCloud2` | Manifold live depth cloud in `lidar`. |
| `/odin1/cloud_slam` | `sensor_msgs/msg/PointCloud2` | Manifold registered SLAM cloud. The project records it for 3D inspection. |
| `/odin1/imu` | `sensor_msgs/msg/Imu` | Manifold IMU data. |
| `/odin1/odometry_highfreq` | `nav_msgs/msg/Odometry` | Manifold high-rate `odom` to `imu` pose. |
| `/odin1/odometry` | `nav_msgs/msg/Odometry` | Manifold lower-rate pose and covariance. |
| `/robot/odometry` | `nav_msgs/msg/Odometry` | Project robot-center, level odometry for Nav2. |
| `/mapping/cloud_filtered` | `sensor_msgs/msg/PointCloud2` | Project mapping input to OctoMap after range, self, body, rate, and voxel filtering. |
| `/mapping/occupancy` | `nav_msgs/msg/OccupancyGrid` | Project-retained live 2D mapping grid. |
| `/odin1/cloud_obstacles` | `sensor_msgs/msg/PointCloud2` | Project floor-free points that mark live Nav2 obstacles. |
| `/odin1/cloud_clearing` | `sensor_msgs/msg/PointCloud2` | Project floor-inclusive endpoints that clear visible free space. |
| `/odin1/cloud_obstacles_host_time` | `sensor_msgs/msg/PointCloud2` | Project-restamped obstacle cloud for navigation Collision Monitor. |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Saved 2D Nav2 map loaded during localization, planning, and navigation. |
| `/global_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | Saved map combined with live obstacles and inflation. |
| `/local_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | Navigation-only rolling costmap for the controller. |
| `/plan` | `nav_msgs/msg/Path` | Latest valid global path. |
| `/local_plan` | `nav_msgs/msg/Path` | Navigation-only DWB controller path. |
| `/compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` | Planner action used by the preview tree and CLI. |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Goal action used by the RViz **Nav2 Goal** tool. |

## Saved map files

Each map is stored under `runtime/maps/MAP_NAME/`. Runtime map data is not
committed to Git.

| File | Use |
|---|---|
| `odin_map.bin` | Odin internal map for relocalization. |
| `nav2_map.pgm` and `nav2_map.yaml` | 2D occupancy map for Nav2. |
| `source_cloud.pcd` | Registered 3D SLAM cloud for inspection. |
| `octomap_mapping.yaml` | Mapping parameters used for this map. |
| `odin1_test_mount.yaml` | Mount calibration used for this map. |
| `metadata.yaml` | Map pairing, frame, format, and driver revision. |

Keep these files together. A Nav2 map and an Odin map from different mapping
sessions do not share the same coordinate system.

## Apply code changes

After a ROS source, launch, parameter, or script change, run:

```bash
./scripts/build.sh
```

After a Dockerfile, Compose file, or image dependency change, run:

```bash
./scripts/setup.sh
```

For diagnostics, see [Odin1 bring-up](docs/bringup/ODIN1.md),
[planning](docs/navigation/PLANNING.md), and
[RViz](docs/visualization/RVIZ.md). For floor-map fault isolation, use the
[OctoMap floor handoff](docs/agents/OCTOMAP_FLOOR_HANDOFF.md).
