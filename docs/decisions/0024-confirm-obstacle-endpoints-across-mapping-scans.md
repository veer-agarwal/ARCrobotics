# 0024: Confirm Obstacle Endpoints Across Mapping Scans

- Status: accepted
- Date: 2026-08-12
- Extends: 0019 and 0023

## Context

The first moving room map kept six occupied components with two cells or
fewer. Two single cells blocked a clear one-meter path. The live Odin obstacle
cloud did not contain points in those cells. The saved source cloud showed
mostly floor data and one elevated return in one affected cell.

One OctoMap hit can make a new voxel occupied. ROS 2 OctoMap Server 2.3.1 also
does not remove these cells: its speck-filter depth test cannot match a valid
leaf depth.

## Decision

Keep the 0.04 m calibrated ground limit. Do not remove small connected
components from a saved 2D map.

Require an obstacle endpoint to appear in two consecutive mapping scans before
it can become occupied. Match the same or an adjacent 3D OctoMap key to allow
normal point jitter. Clear rays and ground endpoints still update immediately.
An empty intervening scan expires an unconfirmed endpoint.

Set the upstream `filter_speckles` parameter to `false`. Include the two-scan
policy in the sealed mapping-configuration identity.

## Effects

- A one-frame elevated floor return cannot create a persistent obstacle.
- A wall, furniture leg, or other thin obstacle appears after its second
  observation, approximately 0.5 to 1.0 seconds at the mapping input rate.
- This policy does not hide small map components after the fact.
- The operator must move slowly and pause for at least one second at each
  useful viewpoint.

## Verification

Unit tests cover repeated hits, adjacent-key jitter, an empty intervening scan,
immediate ground clearing, obstacle clearing, and occupied precedence.

A slow moving room session then saved `room_nav_test_02`. The map retained
walls and furniture without the earlier isolated path-blocking cells. Odin
relocalized after it was moved, and a physical obstacle changed five
consecutive 1 Hz planner-only routes. This verifies the policy on flat indoor
floor. Sloped or uneven floor remains unverified.
