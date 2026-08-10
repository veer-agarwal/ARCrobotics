# 0009: Use a Planner-Only Nav2 Milestone

- Status: accepted
- Date: 2026-08-09

## Context

Mapping, paired map generation, and Odin saved-map localization work. The
project does not have a chassis command interface or a measured robot
footprint. Starting Nav2 motion nodes now would add unverified control output.

The next test needs to prove that Nav2 can combine the saved occupancy map,
the Odin pose, and a goal to compute a global path.

## Decision

Add a planning mode that starts Nav2 Map Server and Planner Server. Use the
NavFn `GridBased` plugin with the static map and inflation layers. Do not plan
through unknown cells.

Use the provisional 0.45 m circular radius from the turret-body decision.
Keep it configurable and replace it after the team measures the final robot.

Accept `ComputePathToPose` goals through a host wrapper. Publish the result on
Nav2's `/plan` topic for RViz. Do not start Controller Server, BT Navigator,
behavior servers, velocity smoothing, or any chassis interface.

Keep Planner Server inactive until the Odin transform tree supplies a pose in
the `map` frame. This prevents a lifecycle transition from waiting inside the
global costmap before relocalization completes.

## Alternatives

- A full Nav2 bring-up was rejected because it could produce velocity output
  before the chassis interface and safety limits exist.
- A kinematic planner was deferred because the first milestone only verifies
  global connectivity on a 2D map.
- Live point-cloud obstacles were deferred until the static-map plan works.

## Effects

- Developers can request paths locally or over SSH without robot motion.
- A successful plan verifies the map, TF, costmap, and planner action chain.
- Planner success does not verify path following or collision avoidance.
- The footprint and map quality can reject valid-looking goals.
- A later motion milestone must add a separate architecture decision and
  movement safety review.
