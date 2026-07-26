# 0006: Retire the remote visualization bridge

- Status: accepted
- Date: 2026-07-25
- Supersedes: 0004

## Context

The remote WebSocket visualization path was harder for the developer to
interpret and troubleshoot than local RViz. Maintaining it added another ROS
package, launch file, public TCP port, operating mode, and long user guide
without contributing to the immediate handheld mapping and relocalization
milestone.

The project needs one mapping workflow with visualization available when
requested, not separate headless and visualization products.

## Decision

Remove the remote visualization bridge, dependency, launch file, TCP port,
runtime mode, and user guide.

Expose mapping through `scripts/run.sh mapping`. Accept `--visualize` on that
same command to start the saved local RViz view. Keep headless mapping as the
default so it remains usable over SSH and during resource-constrained tests.

## Consequences

- Mapping has one entry point and one ROS launch description.
- No visualization service listens on a Jetson network port.
- Local visualization requires an active X11 desktop on the Jetson.
- A future remote-observability requirement needs a new decision based on a
  concrete operator workflow and security model.
