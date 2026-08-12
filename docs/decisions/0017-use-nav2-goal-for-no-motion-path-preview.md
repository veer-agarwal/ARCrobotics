# 0017: Use Nav2 Goal for No-Motion Path Preview

- Status: accepted
- Date: 2026-08-12
- Supersedes: the one-request RViz input in 0009

## Context

Planner-only mode accepted one `ComputePathToPose` request from **2D Goal
Pose**. It could not show automatic path changes while the robot stayed still.

The normal navigation behavior tree is not safe for this test. It starts
`FollowPath`, publishes velocity commands, checks robot progress, and can run
motion recovery actions. A stationary robot fails its progress check even when
game state intentionally prevents movement.

## Decision

Keep `planning` as a no-motion mode. Start Planner Server and BT Navigator, but
do not start Controller Server, behavior servers, Velocity Smoother, Collision
Monitor, or a chassis interface.

Use **Nav2 Goal** and a project behavior tree. While the goal is active, the
tree calls `ComputePathToPose` at 1 Hz. It never calls `FollowPath` or a motion
recovery action. Keep the action active until the developer cancels it. Retry
at 1 Hz when no path is valid.

Reject `NavigateThroughPoses` in this mode with a behavior tree that returns
failure. Keep `plan-path.sh` as a separate one-request diagnostic.

## Alternatives

- Do not use the normal navigation tree with a blocked velocity output. Its
  progress checker would report a stuck robot and start recovery actions.
- Do not add a second custom goal protocol. BT Navigator already supplies the
  Nav2 Goal action, cancellation, preemption, and RViz integration.
- Do not start a controller only to keep the action active. A running sentinel
  in the behavior tree has no motion output.

## Effects

- One RViz goal updates `/plan` at 1 Hz without publishing `cmd_vel`.
- The same model can preview an objective while game state prevents movement.
- A future mission manager can cancel preview and send the objective to the
  normal navigation mode when movement is permitted.
- Planner Server does not publish an empty `/plan` after a failed computation.
  RViz can retain the last valid path until another valid result arrives.
- This mode tests planning and live costmaps. It does not test path following.

## Verification

A controller-free container test used a saved map and static test transforms.
The Nav2 Goal stayed in the executing state, `/plan` measured 0.97 Hz,
cancellation succeeded, and no `cmd_vel` topic existed. A real Odin-localized
preview test remains.
