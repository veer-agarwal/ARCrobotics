# 0020: Filter Both Odin Self-Return Lobes

- Status: accepted
- Date: 2026-08-12
- Supersedes: the single self-return box in 0014 and 0016

## Context

The deterministic floor classifier kept the measured floor free. A clean-map
inspection still showed three black cells at the lidar axes. The earlier
0.25 m to 0.75 m front test did not include these cells.

Live point correlation found a second cluster fixed in the `lidar` frame. Its
median was approximately `(0.076, 0.173, 0.083)` m. Its three-dimensional
range was approximately 0.206 m, so it narrowly passed the Odin 0.20 m minimum
range check. It became an obstacle near `(0.22, -0.13, 0.29)` m in
`turret_link`. The known negative-Z cluster also had a small tail outside its
old box.

The clusters moved with the sensor. They were not room geometry or floor
points. Clearing a footprint in Nav2 could not repair occupied cells already
stored in the static map.

## Decision

Remove points inside either of two disjoint axis-aligned boxes in `lidar`:

1. Negative-Z lobe: `(0.03, 0.12, -0.21)` m through
   `(0.12, 0.25, -0.04)` m.
2. Positive-Z lobe: `(0.05, 0.15, 0.04)` m through
   `(0.11, 0.21, 0.12)` m.

Use the same boxes for the mapping prefilter and the Nav2 obstacle filter.
Keep `/odin1/cloud_raw` unchanged for diagnostics. Keep nearby points between
and outside these boxes.

Do not replace the boxes with a broad planar minimum range or an enlarged
robot-body box. Those methods can hide real nearby obstacles.

Make a new map after this filter changes. An old occupancy map keeps the false
occupied cells.

## Effects

- Both measured sensor-fixed clusters are removed before map insertion and
  live obstacle marking.
- Nearby room returns outside the small measured volumes remain available.
- Another Odin module, mount, or driver calibration can move these clusters.
  Revalidate the boxes after such a change.
- This filter does not change floor classification or the 0.20 m specified
  sensor minimum range.

## Verification

A stationary hardware test processed 180 consecutive filtered scans for more
than 100 seconds. No obstacle endpoint remained in the measured near-body
region. A fresh map had no occupied cell within 0.30 m of the sensor and all
20 cells in the existing front-floor test region were free. It retained 90 of
94 repeatedly observed wall or furniture cells as occupied. The mapping logs
had no ground-plane, RANSAC, TF, queue, heap, or process error.

No map was saved during this diagnostic test. A later stationary session
saved a corrected map, relocalized at the unchanged pose, and produced Nav2
paths. A slow moving map remains necessary for acceptance.
