# MCU and Jetson Bridge

## Current scope

This project keeps the physical bridge external. Opt-in navigation starts the
pinned bridge from the `controls_typec` repository and forwards the final
Collision Monitor `/cmd_vel` through its radar PTY. No ROS component opens the
real MCU serial port.

The contract comes from `nyu_rm_sentry`, branch `cv-tensorrt-adapter`, commit
`11a24d8aa36d67cb55ef2d5186067a3c5facf2b4`.

## Robotless referee test

Build the workspace on the Jetson host:

```bash
./scripts/build.sh
```

Start one explicit scenario:

```bash
./scripts/run-referee-sim.sh idle
./scripts/run-referee-sim.sh running
./scripts/run-referee-sim.sh low_hp
```

Run only one of these commands. Stop it with `Ctrl+C`.

In a second host terminal, verify the state source:

```bash
./scripts/check-referee-sim.sh
```

Change the game phase and remaining time while the simulator runs:

```bash
./scripts/set-game-state.sh 4 180
```

This command sends one `GameStatus` message to
`/referee_sim/set_game_status`. The simulator remains the only publisher on
`/game_status`. It applies the new values to its repeated 2 Hz output. This
test command cannot command motion.

The simulator publishes:

| Topic | Type | Meaning |
|---|---|---|
| `/game_status` | `rm_decision_interfaces/msg/GameStatus` | Match phase and remaining phase time. |
| `/robot_status` | `rm_decision_interfaces/msg/RobotStatus` | Sentry ID, HP, heat, team, and attacked state. |
| `/all_robot_hp` | `rm_decision_interfaces/msg/AllRobotHP` | Both teams' robot, outpost, and base HP. |

The simulator uses the reference hardware source's reliable, volatile QoS and
repeats at 2 Hz. Consumers must use volatile durability so they also work with
real field data. The simulator stops if it detects another publisher on one
of these topics. ROS graph discovery is asynchronous, so a brief overlap is
possible. Do not run the simulator during hardware referee tests. It has no
serial, PTY, Nav2 action, `RobotControl`, or velocity interface.

## Robotless mission test

The mission manager reproduces the reference `center_attack_simple` decision
logic. It adds fail-closed source and freshness checks. It publishes only a
state string. It cannot send a goal or command motion.

Start the complete robotless test:

```bash
./scripts/run-mission-sim.sh idle
```

In a second terminal, inspect both nodes:

```bash
./scripts/check-mission-sim.sh
```

Change the match to its running phase:

```bash
./scripts/set-game-state.sh 4 180
```

With the `idle` robot status, `/mission/state` changes from `STANDBY` to
`RECOVER_HOME`. Start with the `running` scenario to get
`APPROACH_OBJECTIVE`. Start with `low_hp` to get `RECOVER_HOME`.

The decision order is:

1. Disable the policy when `enabled` is false.
2. Fault on duplicate referee sources.
3. Wait for both required messages.
4. Fault when either source disappears or is older than 1.5 seconds.
5. Select `STANDBY` outside game progress `4` or time `0` through `300`.
6. Select `RECOVER_HOME` below 250 HP or above 350 heat.
7. Select `APPROACH_OBJECTIVE` otherwise.

The reference coordinates are stored as non-production examples. The manager
does not publish them. A later executor must use a reviewed Odin map profile,
bridge health, and movement authority before it can call Nav2.

## Hardware topology

The reference uses this topology:

```text
Vision <-> Vision PTY <-> MCU bridge <-> /dev/ttyACM* <-> MCU
Nav    <-> Radar PTY  <-> MCU bridge <-> same connection
```

Only the MCU bridge can open the real serial port. Do not start
`rm_serial_driver` on the same device.

The external bridge carries:

- `SP` frames for vision and gimbal data;
- `SX` frames for chassis and sentry control; and
- `ST` frames for motion and referee telemetry.

The pinned MCU producer, bridge parser, and self-test define `ST` as 39 bytes.
Older prose says 27 bytes because it omits the three measured velocity values.
Use the exact layout and CRC in
[ADR 0022](../decisions/0022-use-the-reference-code-st-frame.md).

Do not copy the backup bridge into this package. Its source revision and
license are not established here. Verify the robot firmware revision, axes,
units, and watchdogs before a connected write test.

## Nav2 execution

Navigation without `--enable-chassis` does not start the adapter. With the
flag, `mcu_velocity_adapter.py` owns the radar PTY, publishes command echoes on
`/mcu/cmd_vel_echo`, and publishes link freshness on
`/mcu/bridge_healthy`. It clamps translation to 0.20 m/s, clamps rotation to
0.35 rad/s, and zeros commands that are more than 0.25 seconds old.

The adapter sends A5 and A3 at 20 Hz. On shutdown it first sends repeated zero
velocity with valid authority, then removes authority. This ordering is
required by the connected MCU firmware.

The sentry firmware multiplies incoming angular velocity by `15000` before
chassis control and returns that internal value in ST telemetry. The adapter
divides the echo by the same pinned scale before publishing
`/mcu/cmd_vel_echo`, so its angular field is again in rad/s. The selected
deployment profile also converts ROS axes to the MCU wire convention and
converts the accepted command echo back to ROS signs. Keep the gimbal-relative
frame enabled so the MCU still owns the gimbal-to-chassis yaw rotation.

The currently flashed board applies X `-1` and Y `+1`. Its deployment profile
sends wire signs X `+1` and Y `-1`, then applies echo signs X `-1` and Y `-1`.
This keeps Nav2 and Foxglove at `+vx` gimbal-forward and `+vy` gimbal-left
without a firmware update.

The adapter independently requires a locally received filtered obstacle cloud
within the last 0.5 seconds. If that heartbeat is missing, it sends zero even
when an upstream Nav2 component publishes a nonzero command. This keeps stale
Collision Monitor input fail-closed at the actuator boundary. The upstream
filter and relay use depth-one latest-sample queues so filtering load replaces
old clouds instead of accumulating latency.

## No-actuator bench result

On 2026-08-22, a Jetson connected only to the MCU board sent a ROS command of
`vx=0.10 m/s`, `vy=0.05 m/s`, and `wz=0`. The MCU returned
`vx=-0.10`, `vy=0.05`, and `wz=0` through the bridge; the X sign matches the
firmware's configured axis inversion. The MCU echo returned to zero after ROS
publishing stopped and was still zero after adapter shutdown. The bridge then
released `/dev/ttyACM0` cleanly.

That result measured the board's still-flashed X `-1`, Y `+1` behavior. The
Jetson compatibility transform now sends a negative wire Y for positive ROS Y
and normalizes the returned command to ROS signs. No MCU reflash is required.
A wheels-up directional test is still required because the bench had no motors.

This verifies the ROS-to-MCU transport, echo parser, stale-command watchdog,
and shutdown-zero sequence. It does not verify chassis direction, wheel
motion, stopping distance, or competition safety.

## Future mission execution

Add a separate mission executor after the real state source is stable. It
should:

1. Subscribe to referee state and bridge health.
2. Check receipt age with a local steady clock.
3. Select or preserve a desired Nav2 goal.
4. Keep planner-only preview active while movement is blocked.
5. Send the goal to normal navigation only after explicit hardware authority.
6. Cancel navigation when state is stale or movement becomes disallowed.

This cancellation is not an emergency stop. The future command path must also
have a velocity timeout, a zero-command shutdown, an MCU watchdog, and a
physical emergency stop.

See [ADR 0021](../decisions/0021-keep-the-hardware-bridge-external.md).
