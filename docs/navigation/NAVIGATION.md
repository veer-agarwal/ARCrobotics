# Run Nav2 Navigation

Navigation mode keeps one goal active. It updates the global path at 1 Hz and
uses split live Odin marking and clearing clouds in both costmaps.

The mode publishes `/cmd_vel`. Chassis output remains disabled unless the
operator supplies `--enable-chassis`.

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

This default command cannot reach the MCU. Read the chassis section before
you enable output.

## Enable chassis output

Complete a no-motor MCU bench test first. Keep a physical emergency stop ready
for every later moving test. Start navigation with the explicit output flag:

```bash
./scripts/run.sh navigation runtime/maps/room_nav_test_02/deployment.yaml \
  --foxglove --enable-chassis
```

The host starts the pinned external `controls_typec` bridge. The ROS adapter
then forwards only the final Collision Monitor `/cmd_vel` output. It limits
translation to 0.20 m/s and rotation to 0.35 rad/s. A command older than 0.25
seconds becomes zero. A missing or stale filtered-cloud heartbeat also forces
zero at the adapter.

Wait for:

```text
MCU bridge ready
MCU chassis output armed
```

Check `/mcu/bridge_healthy` and `/mcu/cmd_vel_echo` before you set a goal.
Stop if health is false or the echo does not respond to a low command. The
adapter uses the deployment profile to normalize the echo to ROS signs and
rad/s. A low command echo should therefore match the bounded ROS command.

The current profile supports the already-flashed board without a firmware
update. It sends MCU-wire `(vx, -vy, wz)` for ROS `(vx, vy, wz)`. The board's
existing X inversion and positive Y calibration then match right-stick up and
right-stick left at the shared chassis-command boundary. Do not change these
signs from observation alone. Test one axis at a time with the wheels lifted.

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
- Chassis output requires `--enable-chassis`.
- The adapter clamps translation to 0.20 m/s and rotation to 0.35 rad/s.
- The adapter sends zero after 0.25 seconds without a fresh command.
- Shutdown sends zero while authority is valid, then releases authority.
- Do not run a moving test without an emergency stop and a clear test area.

Use [planning mode](PLANNING.md) when you need a path test that cannot publish
velocity commands.
