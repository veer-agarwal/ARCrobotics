# 0011: Use the Standard Nav2 Navigation Loop

- Status: accepted
- Date: 2026-08-09
- Supersedes: the no-motion milestone limits in 0009 and 0010

## Context

The planner-only milestone proved that the saved map, Odin localization, live
point cloud, and Nav2 global planner connect correctly. One planning request
does not update its path when a moving obstacle blocks that path.

The RoboMaster sentry needs one persistent goal. It must update the global
path and use current obstacles while it follows that path.

## Decision

Add a separate `navigation` mode. Keep `planning` as a no-motion diagnostic.

Use Nav2's default `NavigateToPose` behavior tree. It replans the global path
at 1 Hz and runs standard recovery actions. Start Planner Server, Controller
Server, Smoother Server, Behavior Server, BT Navigator, Waypoint Follower,
Velocity Smoother, and Collision Monitor after Odin publishes `map -> odom`.

Use DWB as the first holonomic controller. Use conservative and provisional
X, Y, yaw, acceleration, and deceleration limits. Use `/odin1/cloud_raw` in
both live costmaps. Keep the static occupancy map in the global costmap.

Route commands through these topics:

```text
Controller Server -> /cmd_vel_nav
Velocity Smoother -> /cmd_vel_smoothed
Collision Monitor -> /cmd_vel
```

Use a provisional square stop zone around the 0.45 m circular footprint. Do
not add a chassis adapter in this milestone. Nav2 can publish `/cmd_vel`, but
the project cannot move hardware until the team approves that adapter and its
safety limits.

Odin cloud stamps use device uptime. Collision Monitor compares sensor stamps
with host ROS time. Republish the raw cloud with a host-time stamp only for
Collision Monitor. Use the latest `lidar -> imu` transform for that stop-zone
check. Keep the original cloud and stamps for both Nav2 costmaps.

## Alternatives

- Do not add a custom timer to the RViz goal bridge. Nav2 already owns goal
  persistence, replanning, control, and recovery behavior.
- Do not use the accumulated SLAM cloud for dynamic obstacles. It can retain
  old positions of moving objects.
- Do not select final controller limits before the team measures the robot and
  tests the chassis interface.

## Effects

- One Nav2 RViz goal stays active while the global path updates.
- The local controller uses a rolling live costmap at a higher rate than the
  global replanner.
- Collision Monitor can replace the final command with a stop command.
- Collision Monitor keeps a 0.5 second source timeout on the restamped cloud.
- Recovery actions can also publish velocity commands.
- No repository component consumes `/cmd_vel` or commands a motor.
- A stationary handheld test can verify node activation and topic flow. It
  cannot verify path following, stopping distance, or chassis kinematics.

## Open risks

- The footprint, obstacle height band, stop zone, and motion limits are not
  measured.
- DWB parameters are not tuned for the sentry.
- Raw obstacle cells do not predict opponent motion.
- The future turret-to-chassis adapter must transform velocity commands and
  enforce an independent emergency stop.
