# 0013: Use an Odin-Sized Handheld Planning Footprint

- Status: accepted
- Date: 2026-08-09

## Context

Planner-only mode tests the Jetson and Odin1 as a handheld rig. The final
chassis dimensions are not available. The provisional 0.45 m robot radius and
0.65 m inflation radius made the localized Odin pose non-traversable in a
small room map. The saved-map cell at the pose was free, but the live global
costmap assigned it cost 99.

## Decision

Use a 0.06 m circular sensor radius, 0.02 m footprint padding, and 0.15 m
inflation radius in planner-only mode. These values approximate the Odin1
enclosure for handheld tests.

Keep the standard navigation profile unchanged. Do not use the handheld
profile to command a chassis.

## Effects

- Small-room tests can evaluate the map, TF, costmap, and global planner.
- The test path represents sensor clearance, not robot clearance.
- The team must measure and configure the full robot footprint before motion
  tests.
