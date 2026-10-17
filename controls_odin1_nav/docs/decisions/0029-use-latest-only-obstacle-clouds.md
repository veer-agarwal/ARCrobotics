# 0029: Use Latest-Only Obstacle Clouds

- Status: accepted
- Date: 2026-08-22

## Context

The Odin publishes point clouds faster than the Jetson Nano can classify them.
Rate-limiting inside the subscription callback did not prevent DDS from queuing
older clouds. Under navigation load, Collision Monitor received clouds 0.5 to
0.98 seconds late, rejected them as stale, and alternated between stop and
continue states.

Collision Monitor ignores a stale source. That behavior alone is not an
acceptable fail-closed actuator boundary.

## Decision

Use best-effort, depth-one QoS for the live obstacle-cloud pipeline. At the
configured processing rate, atomically take and classify only the newest
pending cloud. Intermediate clouds may be replaced before processing.

Keep device timestamps on the marking and clearing clouds used by the Nav2
costmaps. Restamp only the depth-one Collision Monitor relay after filtering.

Independently require a locally received Collision Monitor cloud within 0.5
seconds at the opt-in MCU velocity adapter. Send zero when that heartbeat is
missing or stale.

## Effects

- Expensive filtering cannot accumulate an unbounded queue of old frames.
- Collision Monitor receives the newest completed classification with host
  time while costmap transform behavior remains unchanged.
- Intermediate sensor frames are intentionally dropped under load.
- A filter stall, relay failure, or missing cloud closes chassis output at the
  final adapter even if an upstream Nav2 node remains active.
- Mapping retains its separate cloud pipeline and is unchanged.
