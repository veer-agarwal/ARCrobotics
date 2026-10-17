# Deployment Profile

The deployment profile is the operator input for a robot and map. It keeps the
physical robot values, Odin mount values, saved-map identity, and named mission
points in one reviewed file.

The unbound current test profile is
`config/deployments/current_test_setup.yaml`. Use it only with the measured
square test rig.

## Contents

The profile has these strict top-level sections:

| Section | Contents |
|---|---|
| `schema_version` and `profile` | File format and deployment name |
| `frames` | ROS frame names |
| `robot` | Body dimensions, footprint, padding, and height limits |
| `odin1` | Body-to-IMU transform, minimum range, and exclusion volumes |
| `mapping` and `nav2` | Map recording, Map Saver, OctoMap, and Nav2 values |
| `mcu` | Jetson wire and echo calibration for the flashed control firmware |
| `map` | Map name, files, and sealed identity |
| `mission` | Named points in the `map` frame |

Field names state each unit. Examples include `_m`, `_hz`, `_sec`, `_rad`, and
`_deg`. Quaternions use ROS XYZW order. The profile stores the human-facing
transform from the robot body to the Odin IMU. The resolver makes the inverse
transform that ROS needs.

Do not put factory calibration, firmware, credentials, bags, point clouds, or
map data in a committed profile.

The current board keeps its flashed external-command calibration unchanged.
Use these values unless a bench test proves that a different board needs a
different interface calibration:

```yaml
mcu:
  wire_command_sign: {vx: 1.0, vy: -1.0, wz: 1.0}
  command_echo_sign: {vx: -1.0, vy: -1.0, wz: 1.0}
  firmware_angular_command_scale: 15000.0
```

`wire_command_sign` converts ROS turret-frame commands immediately before the
Jetson writes the MCU packet. `command_echo_sign` converts the accepted MCU
telemetry back to ROS signs. Each sign must be exactly `-1` or `1`. This
section is not part of the map-making identity, so correcting an interface
calibration does not require a new map.

## Life cycle

### 1. Make an unbound profile

For the current test rig, copy its reviewed source profile:

```bash
cp config/deployments/current_test_setup.yaml \
  config/deployments/arena_01.yaml
```

Set `profile.name` and `map.name` to unique values. Keep `map.binding: null`.
The map name selects `runtime/maps/<map-name>/`. Mapping does not overwrite an
existing map directory.

Do not copy mount values to a different robot. Measure the Odin position and
orientation again after a mount change.

### 2. Make the map

Pass the unbound profile to mapping mode:

```bash
./scripts/run.sh mapping config/deployments/arena_01.yaml --visualize
```

Mapping generates ROS parameter files under ignored `runtime/` storage. These
files are not a second configuration source.

Move the complete robot through the mapped area. Keep it level. Verify that
clear floor is free and that barriers are occupied.

### 3. Seal the profile

Keep mapping active. In a second host terminal, run:

```bash
./scripts/save-map.sh config/deployments/arena_01.yaml
```

The save must complete all paired artifacts before it records their hashes.
It hashes the Odin BIN, Nav2 YAML, referenced PGM, and source PCD. A partial
save does not seal the profile.

The save writes the sealed copy to
`runtime/maps/arena_01/deployment.yaml`. The seal identifies the exact Odin
localization map, Nav2 map, and map-making robot and sensor values. Keep this
file with its map directory when you move it to another Jetson. The save does
not change the unbound profile in `config/deployments/`.

The mapping identity covers the frame, robot, Odin, mapping, and map-name
sections. A change in one of these sections requires a new map. Nav2 tuning and
mission points do not change the mapping identity.

The current mapping profile records the source cloud at 0.05 m. Map Saver uses
a 0.25 free threshold and a 0.65 occupied threshold. These values are part of
the mapping identity.

### 4. Define mission points

The current sentry profile declares these required roles:

```text
red_home, blue_home, objective
```

Store each pose in the sealed map's `map` frame. Use the profile tool for each
change. It updates the sealed profile but does not change the saved-map
artifact seal. The profile can declare more reviewed roles later.

The reference MCU code defines `team_color=false` as red and
`team_color=true` as blue. A future mission executor will use this value to
select `red_home` or `blue_home`. The current mission manager cannot send a
Nav2 goal or a movement command.

The validator must confirm that the complete padded footprint is in known-free
PGM cells. Inspect each accepted point in planner-only mode too. A valid
static point can still have a live obstacle.

Use a numeric `map`-frame pose from the Jetson host:

```bash
./scripts/set-mission-goal.sh runtime/maps/arena_01/deployment.yaml \
  red_home 1.20 -0.40 180
```

To capture a point in RViz, keep planning mode active with the same sealed
profile. Run the command without coordinates:

```bash
./scripts/set-mission-goal.sh runtime/maps/arena_01/deployment.yaml blue_home
```

Select **2D Goal Pose** in RViz. Click and drag on the point. The command
updates the sealed profile atomically. It rejects a pose if any cell under the
padded footprint is occupied, unknown, or outside the map.

List and validate the points:

```bash
./scripts/set-mission-goal.sh runtime/maps/arena_01/deployment.yaml --list
./scripts/set-mission-goal.sh runtime/maps/arena_01/deployment.yaml --validate
```

Validation fails until every name in `required_goal_names` has a checked pose.
Missing roles do not prevent manual localization or planning.

### 5. Start an operational mode

Pass the map-local sealed profile to localization, planning, or navigation:

```bash
./scripts/run.sh planning runtime/maps/arena_01/deployment.yaml --visualize
```

Startup must stop if an artifact is absent, a hash differs, or the
robot-and-mount identity differs from the map seal.

The supported hardware modes also share one host lock. Stop the active Odin
mode before you start another one. Do not bypass `scripts/run.sh` with a second
driver container.

Do not bypass a profile validation failure. Restore the exact artifacts or
make a new map.

### 6. Test alliance decisions without motion

Start the decision-only simulator:

```bash
./scripts/run-mission-sim.sh running
```

In a second host terminal, change the fake robot state:

```bash
./scripts/set-robot-state.sh red 200 100
./scripts/set-robot-state.sh blue 200 100
```

Low health selects the applicable symbolic home role. The reference MCU
meaning is `team_color=false` for red and `team_color=true` for blue. A healthy
robot in the running phase selects `objective`.

The simulator and mission manager cannot call Nav2 or command motion. Mission
execution remains future work.

## Current square test setup

The current setup uses these reviewed facts:

- a 0.3048 m square test body;
- the Odin at the front center, elevated above the floor;
- an intentional Odin case roll;
- a 0.20 m minimum sensor range;
- a 0.02 m Nav2 footprint padding;
- ground classification from -0.04 m through +0.04 m in `turret_link`; and
- obstacle marking above +0.04 m through +0.50 m.

The profile also keeps the measured mount transform and the two measured Odin
self-return boxes. Read [ADR 0015](../decisions/0015-use-a-calibrated-front-mount-and-planar-robot-frame.md),
[ADR 0019](../decisions/0019-use-deterministic-octomap-ground-classification.md),
and [ADR 0020](../decisions/0020-filter-both-odin-self-return-lobes.md)
before you change these values.

## Generated ROS files

The resolver makes `mount.yaml`, `octomap.yaml`, `planner.yaml`, `nav2.yaml`,
and `manifest.json` under ignored `runtime/` storage. Treat these files as
runtime outputs.

If a generated value is wrong, correct the deployment profile or generator.
Do not make a persistent correction only in generated YAML.

See [ADR 0023](../decisions/0023-use-one-deployment-profile.md) for the design
rules.
