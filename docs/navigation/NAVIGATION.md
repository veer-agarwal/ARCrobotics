# Run Nav2 Navigation

Navigation mode keeps one goal active. It updates the global path at 1 Hz and
uses split live Odin marking and clearing clouds in both costmaps.

The mode publishes `/cmd_vel`. This repository does not forward that topic to
a chassis.

Use the calibrated [test mount and frames](../bringup/ODIN1.md#test-mount-and-frames).

## Start

Run on the Jetson host:

```bash
./scripts/run.sh navigation runtime/maps/room_nav_test_02/deployment.yaml \
  --visualize
```

Use the sealed `deployment.yaml` written by `save-map.sh`. Startup stops if a
paired map artifact is missing or its hash differs.

Wait for these messages:

```text
relocalization success!
Nav2 navigation is active.
```

Move the Odin slowly through a familiar area if it does not match while it is
stationary.

## Set one persistent goal

In RViz, select **Nav2 Goal**. Click a free cell and drag the arrow to select
the final direction.

The green global path updates while the goal is active. The orange local plan
shows the controller's current path. The local and global costmaps show live
Odin obstacles.

The obstacle filter removes the test robot, two measured Odin self-return
lobes, and floor points from obstacle marking. A second cloud retains floor endpoints for
clearing. Stop the test if the robot cell becomes lethal on clear floor.

Use the **Navigation 2** panel to cancel the goal. Press `Ctrl+C` in the host
terminal to stop all nodes.

## Current safety boundary

- The controller uses provisional holonomic limits.
- Nav2 uses the current 0.3048 m square test footprint.
- Collision Monitor uses a 0.10 m stop margin around that square.
- Recovery actions can produce velocity commands.
- No chassis adapter subscribes to `/cmd_vel`.
- Do not connect `/cmd_vel` to a robot before a movement safety review.

Use [planning mode](PLANNING.md) when you need a path test that cannot publish
velocity commands.
