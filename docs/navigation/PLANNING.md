# Test Nav2 Path Planning

Planning mode keeps a Nav2 Goal active and updates its global path at 1 Hz. It
does not start a controller, publish velocity commands, or move a robot.

Use the calibrated [test mount and frames](../bringup/ODIN1.md#test-mount-and-frames).

## Start planning mode

Use a complete paired map. Run on the Jetson host:

```bash
./scripts/run.sh planning runtime/maps/room_nav_test_02/deployment.yaml \
  --visualize
```

Use the sealed `deployment.yaml` written by `save-map.sh`. Startup stops if a
paired map artifact is missing or its hash differs.

This command starts these nodes:

- Odin driver in saved-map localization mode
- Nav2 Map Server and its lifecycle manager
- Nav2 Planner Server and its lifecycle manager
- Nav2 BT Navigator with the project path-preview behavior tree
- RViz when `--visualize` is present

Wait for `relocalization success!`. The activation gate then starts Planner
Server and BT Navigator. Wait for `Nav2 path preview is active.`

## Preview a path in RViz

Select **Nav2 Goal**. Click a free cell and drag the arrow to set the final
direction. The goal stays active until you cancel it. The preview behavior
tree requests a new path at 1 Hz. Planner Server publishes each valid result
on `/plan`. RViz shows it as a green line.

The **Live Global Costmap** display combines these inputs:

- The saved occupancy map for permanent structures
- `/odin1/cloud_obstacles` for floor-free live obstacle marking
- `/odin1/cloud_clearing` for floor-based free-space ray tracing
- The square test footprint and inflation distance

Put an obstacle across the path. Wait for the costmap and path to update.
Remove the obstacle. A later clearing ray must pass through the old cell
before the path can use it again.

Use the **Navigation 2** panel to cancel the preview. If no path is valid, the
tree retries at 1 Hz. RViz can retain the previous green line until Planner
Server publishes another valid path. Read the terminal before you treat that
line as current.

## Request a path in a terminal

Open a second Jetson host terminal. Enter a goal in the map frame:

```bash
./scripts/plan-path.sh 1.5 -0.5 90
```

The values are X metres, Y metres, and yaw degrees. Yaw is optional. A
successful request reports the pose count, path length, and planning time.

This terminal command makes one request. It does not replace or update the
active RViz preview. The goal and current Odin pose must be in free map cells.
The planner rejects occupied and unknown cells.

Reject the test if floor under or in front of the Odin becomes red or purple
when the robot approaches it. The mount-relative filter must keep that floor
out of `/odin1/cloud_obstacles`.

To store a reviewed mission pose, use `set-mission-goal.sh`. Numeric and RViz
capture procedures are in the
[deployment profile guide](../integration/DEPLOYMENT_PROFILE.md#4-define-mission-points).

## Verified stationary smoke test

On 2026-08-12, Odin relocalized against a new corrected stationary map in
approximately four seconds. Planning mode produced a 17-pose, 0.97 m path.
A temporary software obstacle across that route changed it to a 26-pose,
approximately 1.5 m detour. After the obstacle publisher stopped and the
costmap was cleared, the short path returned. All sampled path poses were free
in both `/map` and `/global_costmap/costmap`. No `/cmd_vel` topic existed.

This verifies localization, costmap input, replanning, and the no-motion
boundary. It does not verify a moving robot or a competition-size map.

## Verified moving-map and physical-obstacle test

On 2026-08-12, a slow moving room session produced and sealed
`room_nav_test_02`. Odin relocalized after the sensor was moved from its saved
pose. A planner-only Nav2 Goal produced a 25-pose, 1.381 m baseline route.

A physical obstacle placed across the route appeared in the live global
costmap. Five consecutive 1 Hz replans converged on a 17-pose, 1.345 m route.
The route moved by as much as 0.208 m and averaged 0.132 m displacement from
the baseline. The preview exposed no `/cmd_vel` topic.

This verifies the moving map, saved-map relocalization, live obstacle marking,
and planner-only dynamic replanning. It does not verify chassis motion.

## Current planner limits

- The planner is NavFn with the `GridBased` identifier.
- The global costmap combines the saved map, split Odin clouds, and inflation.
- The test profile uses a 0.3048 m square footprint, 0.02 m padding, and a
  0.18 m inflation radius.
- `base_footprint` is level. The Odin keeps its rolled `imu` frame.
- Unknown map cells are not traversable.
- Live obstacle marking uses 0.04 m to 0.50 m above `turret_link` ground.
- The preview tree replans at 1 Hz while the Nav2 Goal is active.
- The preview tree contains `ComputePathToPose`. It does not contain
  `FollowPath` or recovery actions.
- Multi-pose navigation is disabled in planning mode.
- The standard obstacle layer clears by ray tracing. It does not track a robot
  or predict its motion.
- No Nav2 Controller Server, behavior server, or velocity node starts.
- No project node publishes `/cmd_vel`.

Do not use the square test footprint for chassis motion. The rotating
competition chassis needs a conservative swept footprint and a movement safety
review. Build a clean map before you evaluate route quality.

## Stop

Cancel the goal in RViz. Press `Ctrl+C` in the planning terminal. This stops
the Odin driver, Map Server, Planner Server, BT Navigator, lifecycle managers,
and RViz.
