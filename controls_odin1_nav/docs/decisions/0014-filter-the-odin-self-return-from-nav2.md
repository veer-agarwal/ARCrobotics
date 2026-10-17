# 0014: Filter the Odin Self-Return from Nav2

- Status: accepted
- Date: 2026-08-09
- Supersedes: the direct raw-cloud inputs in 0010 and 0011

## Context

The Nav2 global costmap repeatedly assigned a high cost to the localized Odin
pose. A dense point cluster moved with the sensor. Ten frames put its median
near `(0.072, 0.181, -0.127)` m in the `lidar` frame. The median varied by less
than 2 mm. The cluster remained after the handheld rig moved.

Increasing the minimum sensor range would hide all nearby obstacles. Enlarging
the robot footprint would make the small test map unusable.

## Decision

Publish `/odin1/cloud_obstacles` for Nav2. Remove finite points inside one
configurable axis-aligned box in the `lidar` frame. Use the measured box from
`(0.03, 0.12, -0.20)` m to `(0.11, 0.23, -0.05)` m.

Use the filtered cloud for both costmaps and Collision Monitor. Keep the raw
cloud unchanged for diagnostics. If the input frame changes, publish the cloud
unchanged and report an error.

## Effects

- The measured self-return does not inflate the sensor pose.
- Nearby returns outside the small box remain available to Nav2.
- A mount change can move the self-return outside the box or put a real robot
  part inside it. Verify and update the box after each mount change.
- This filter does not replace a final robot model or a full body filter.
