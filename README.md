# Controls Odin1 Nav

ROS 2 Humble mapping, localization, path planning, and navigation for an
NVIDIA Jetson Orin Nano and a Manifold Tech Odin1.

Run all commands on the Jetson host from the repository root. The scripts
start the required Docker containers. Do not enter a container first.

## Quick start

For a new Jetson, use the [new Jetson procedure](docs/bringup/NEW_JETSON.md).
Then run:

```bash
./scripts/setup.sh
./scripts/preflight.sh --probe-odin
```

Make a map with the unbound current test profile:

```bash
./scripts/run.sh mapping config/deployments/current_test_setup.yaml --visualize
```

Keep mapping active. In a second terminal, save and seal the map:

```bash
./scripts/save-map.sh config/deployments/current_test_setup.yaml
```

Wait for `Map transfer completed and deployment profile sealed.` Then stop
mapping with `Ctrl+C`.

Preview a path without motion commands:

```bash
./scripts/run.sh planning runtime/maps/current_test_map/deployment.yaml --visualize
```

Wait for `relocalization success!` and `Nav2 path preview is active.` In RViz,
select **Nav2 Goal**. Click and drag on a free cell. Cancel the preview in the
**Navigation 2** panel.

## Deployment profile

One YAML profile selects the robot geometry, Odin mount, map, Nav2 settings,
and mission goals. Mapping requires an unbound profile. A successful save
writes a sealed copy to `runtime/maps/<map-name>/deployment.yaml`.

Localization, planning, navigation, and offline view require the sealed copy.
They stop before launch if a paired map file is missing or changed. Generated
ROS parameter files under `runtime/` are implementation details. Do not edit
them as source configuration.

Hardware modes share one host lock. Stop the active Odin mode before you
start another one.

Use the [deployment profile guide](docs/integration/DEPLOYMENT_PROFILE.md) to
make another profile, change the robot or mount, or define mission goals.

## Command reference

| Command | Purpose |
|---|---|
| `./scripts/setup.sh` | Build the image, import the pinned Odin driver, and build the workspace. |
| `./scripts/preflight.sh [--probe-odin]` | Check the host and optional Odin connection. |
| `./scripts/build.sh` | Rebuild the ROS workspace after a source change. |
| `./scripts/run.sh odometry` | Run a profile-independent Odin diagnostic. |
| `./scripts/run.sh mapping PROFILE [--visualize]` | Start Odin mapping and paired map recording. `PROFILE` must be unbound. |
| `./scripts/save-map.sh PROFILE` | Save the active mapping session and seal its profile. |
| `./scripts/run.sh view-map SEALED_PROFILE` | View a saved map without the Odin. |
| `./scripts/run.sh localization SEALED_PROFILE [--visualize]` | Start saved-map localization without Nav2 planning. |
| `./scripts/run.sh planning SEALED_PROFILE [--visualize]` | Start persistent, no-motion Nav2 path preview. |
| `./scripts/plan-path.sh X Y [YAW_DEGREES]` | Request one path while planning mode runs. |
| `./scripts/run.sh navigation SEALED_PROFILE [--visualize]` | Start standard Nav2 planning and control. |
| `./scripts/set-mission-goal.sh SEALED_PROFILE GOAL [X_M Y_M YAW_DEG]` | Set `red_home`, `blue_home`, or `objective`. Omit the pose to capture it in RViz. |
| `./scripts/set-mission-goal.sh SEALED_PROFILE --list\|--validate` | List goals or require all declared goals. |
| `./scripts/run-referee-sim.sh idle\|running\|low_hp` | Publish fake referee state without motion interfaces. |
| `./scripts/set-game-state.sh GAME_PROGRESS STAGE_REMAIN_TIME` | Change the fake match phase and remaining time. |
| `./scripts/set-robot-state.sh red\|blue CURRENT_HP SHOOTER_HEAT [ROBOT_ID]` | Change fake alliance, health, and heat. |
| `./scripts/run-mission-sim.sh idle\|running\|low_hp` | Run fake referee state and the decision-only mission manager. |
| `./scripts/check-referee-sim.sh` | Check fake referee topics and the no-motion boundary. |
| `./scripts/check-mission-sim.sh` | Check mission state and the no-motion boundary. |

Use `--visualize` only from a Jetson desktop terminal. Omit it for SSH or
headless operation.

## Responsibilities

The Odin does sensor processing, odometry, SLAM, internal map storage, and
saved-map relocalization. The pinned `odin_ros_driver` publishes Odin clouds,
IMU data, odometry, TF, and the map command interface.

The `ultraviolet_odin1_nav` package:

- applies the profile's robot-to-Odin mount transform;
- publishes level robot odometry on `/robot/odometry`;
- removes blind-zone, self, robot-body, and floor obstacle returns;
- makes the 2D occupancy map that Nav2 requires;
- records the registered Odin SLAM cloud for inspection;
- supplies live obstacle and clearing clouds to Nav2; and
- starts mapping, localization, planning, navigation, and RViz modes.

The package does not replace Odin SLAM or Nav2. It does not publish a
`LaserScan`.

Mapping data flow:

```text
/odin1/cloud_raw
  -> /mapping/cloud_filtered
  -> calibrated project OctoMap Server
  -> /mapping/occupancy
  -> nav2_map.pgm + nav2_map.yaml
```

The same save also writes `odin_map.bin` for Odin relocalization and
`source_cloud.pcd` for 3D inspection.

Planning and navigation use these live clouds:

```text
/odin1/cloud_obstacles   marks obstacles
/odin1/cloud_clearing    clears visible free space
```

The profile stores the measured transform from `turret_link` to the Odin IMU.
The driver and project publish this TF tree:

```text
odom
├── map                  Odin, after relocalization
├── imu
│   ├── lidar
│   └── turret_link      project mount transform
└── base_footprint       project level robot pose
```

## Planning and movement boundary

Planning mode uses a project `NavigateToPose` behavior tree. It computes a
new `/plan` at 1 Hz but has no `FollowPath` action, controller, recovery node,
or velocity publisher. It stays active until the operator cancels the goal.

Navigation mode uses standard Nav2 control and can publish:

```text
/cmd_vel_nav -> /cmd_vel_smoothed -> /cmd_vel
```

This repository does not forward `/cmd_vel` to a chassis. Chassis integration
and robot movement are future work.

The mission manager consumes `/game_status` and `/robot_status`. It publishes
only `/mission/state`. It selects the symbolic role `objective` when healthy
and `red_home` or `blue_home` for recovery. The reference MCU meaning is
`team_color=false` for red and `team_color=true` for blue. No current mission
component sends a Nav2 goal or motion command.

## Important ROS interfaces

| Interface | Purpose |
|---|---|
| `/odin1/cloud_raw` | Manifold live depth cloud. |
| `/odin1/cloud_slam` | Manifold registered SLAM cloud. |
| `/odin1/odometry_highfreq` | Manifold high-rate Odin pose. |
| `/robot/odometry` | Project level robot pose for Nav2. |
| `/mapping/occupancy` | Live 2D mapping grid. |
| `/odin1/cloud_obstacles` | Floor-free live Nav2 obstacles. |
| `/odin1/cloud_clearing` | Free-space ray endpoints. |
| `/map` | Saved 2D Nav2 map. |
| `/global_costmap/costmap` | Saved map with live obstacles and inflation. |
| `/plan` | Latest valid global path. |
| `/navigate_to_pose` | RViz **Nav2 Goal** action. |
| `/game_status` | Referee match phase and remaining time. |
| `/robot_status` | Referee robot HP, heat, and alliance. |
| `/mission/state` | Decision-only mission state. |

## Saved map files

Each ignored `runtime/maps/<map-name>/` directory contains:

- `deployment.yaml`: sealed profile and exact artifact hashes;
- `odin_map.bin`: Odin relocalization map;
- `nav2_map.pgm` and `nav2_map.yaml`: Nav2 occupancy map;
- `source_cloud.pcd`: registered 3D map cloud;
- `resolved_mount.yaml` and `resolved_mapping.yaml`: generated settings used
  for that map; and
- `metadata.yaml`: map and driver metadata.

Keep the directory together. Do not mix files from different mapping
sessions.

## More information

- [Deployment profiles](docs/integration/DEPLOYMENT_PROFILE.md)
- [Odin1 bring-up](docs/bringup/ODIN1.md)
- [RViz](docs/visualization/RVIZ.md)
- [Planner-only mode](docs/navigation/PLANNING.md)
- [Navigation mode](docs/navigation/NAVIGATION.md)
- [MCU and Jetson bridge](docs/integration/MCU_JETSON_BRIDGE.md)
