# 0007: Pair the Odin Map with a Nav2 Occupancy Map

- Status: accepted
- Date: 2026-08-09

## Context

The Odin1 uses a proprietary `.bin` map for relocalization. Nav2 uses a 2D
occupancy map for global planning. These files have different purposes but
must describe the same mapping session and coordinate system.

Manifold's navigation stack records an Odin map and a PCD. It projects the PCD
into an occupancy map. It then uses Odin mode `2` for relocalization.

## Decision

Use the same two-mode workflow:

1. Mapping mode saves the Odin `.bin` and the matching PCD.
2. Mapping mode converts the PCD to `nav2_map.pgm` and `nav2_map.yaml`.
3. Relocalization mode loads the Odin `.bin` and the static Nav2 map.

Use the Odin `map -> odom` transform. Do not run AMCL. Do not use a live
point-cloud conversion as the primary competition map.

Start with Manifold's map-generation values: 0.1 m resolution, a -0.1 m to
+0.1 m obstacle-height band, and 1.0 m padding. Keep these values
configurable. Validate them with the final sensor mount and an arena map.

## Effects

- Each complete map has one localization file and one planning map.
- Each map keeps a copy of the converter settings that generated it.
- The occupancy-map coordinates come from the mapping session's `odom` frame.
  Odin relocalization aligns the current `odom` frame with that saved map.
- A bad height band can mark the floor or omit obstacles.
- The static map does not show a moved robot or another temporary obstacle.
  A future Nav2 local costmap will use live Odin data.
- The team must reject a map that shows drift or a bad occupancy projection.
