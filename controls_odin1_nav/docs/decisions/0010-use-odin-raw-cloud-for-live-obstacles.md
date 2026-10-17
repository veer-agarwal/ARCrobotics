# 0010: Use the Odin Raw Cloud for Live Obstacles

- Status: accepted
- Date: 2026-08-09
- Supersedes: the live-obstacle deferral in 0009 and the driver-frame
  observation in 0001

## Context

The saved occupancy map contains permanent arena structures. It cannot show a
team or enemy robot that moves after mapping. Odin1 supplies the current depth
returns on `/odin1/cloud_raw`.

The project needs to test dynamic path changes without starting motion control.
Saving live robots into the static map would create permanent ghost obstacles.

## Decision

Add Nav2's `ObstacleLayer` to the planner global costmap. Use
`/odin1/cloud_raw` as a `PointCloud2` marking and clearing source. Combine it
with the static layer by maximum cost. Apply inflation after both layers.

Driver v0.14.0 publishes the live chain `odom -> imu -> lidar`. Use `imu` as
the planner robot base for the handheld milestone. The raw cloud uses `lidar`.
The final turret frame remains a separate integration decision.

Start with a -0.20 m to +0.50 m height band relative to the saved Odin map, a
0.20 m minimum range, a 4.00 m marking range, and a 4.50 m clearing range.
Treat all values as provisional until the final sensor mount is measured.

Add an RViz `/goal_pose` bridge. Each **2D Goal Pose** click requests one
`ComputePathToPose` result. Do not start a controller, navigator, behavior
server, or velocity publisher.

## Alternatives

- Do not rebuild the static map continuously. It must remain stable for
  localization and permanent structures.
- Do not use `/odin1/cloud_slam` for live obstacles. It is an accumulated SLAM
  product and can retain moved geometry.
- Defer a temporal voxel layer or tracked-object layer until the standard
  obstacle layer has a hardware test.

## Effects

- The planner can route around current raw-cloud returns.
- New point-cloud rays can clear old obstacle cells.
- Obstacles do not expire only because time passes.
- One click produces one path. Automatic replanning remains future work.
- Fast opponent motion needs a later local costmap, controller, and obstacle
  memory or tracking decision.
