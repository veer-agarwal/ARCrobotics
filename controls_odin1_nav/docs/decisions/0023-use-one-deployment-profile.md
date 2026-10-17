# 0023: Use One Deployment Profile

- Status: accepted
- Date: 2026-08-12
- Extends: 0007, 0015, 0019, and 0020
- Supersedes: the split mount and mapping configuration-source clauses in
  0016 and 0018

## Context

The current operator selects a map name at startup. Robot geometry, Odin mount
calibration, point filters, Nav2 settings, and mission points are in separate
files. A valid value in one file can still conflict with another file. A map
can also be loaded with a different robot or mount configuration from the one
that made it.

The robot must use one reviewed set of physical and map-specific values. ROS
node parameter files are necessary, but they are not a good operator
interface.

## Decision

Use one versioned YAML deployment profile as the operator-selected input for
mapping, localization, planning, navigation, and offline map view.

Use these strict top-level sections:

```text
schema_version, profile, frames, robot, odin1, mapping, nav2, map, mission
```

The profile contains these source values:

- robot dimensions, footprint, padding, and obstacle-height limits;
- the measured robot-body-to-Odin-IMU transform and sensor exclusion volumes;
- the map name, map files, and cryptographic map identity; and
- named mission points in the `map` frame.

Do not put Odin factory calibration, runtime sensor data, credentials, or
firmware in the profile.

Mapping starts only with an unbound profile. The save operation writes all map
products and seals a map-local copy. The seal contains exact SHA-256 values for
the Odin BIN, Nav2 YAML, referenced PGM, and source PCD. It also identifies the
map-making configuration. Localization, planning, navigation, and offline view
must stop before launch if a required artifact is absent or a hash does not
match.

The deployment profile is the human-edited source. Generate ROS parameter
files from it for each run. Treat generated files as runtime implementation
details. Do not maintain duplicate physical values by hand in generated ROS
files.

Store the human-facing rigid transform from the robot body to the Odin IMU.
Derive its inverse ROS transform. Also derive the body exclusion volume and
collision polygon from the reviewed robot geometry. Do not ask operators to
maintain these dependent values.

Use explicit unit suffixes such as `_m`, `_hz`, `_sec`, `_rad`, and `_deg` in
the schema. Do not infer a unit from a bare number.

Include the map-making robot and sensor values in the sealed identity. A
change to those values requires a new map. Permit named mission points to be
added after the map is sealed. Validate the complete padded footprint at each
point against known-free cells in the unchanged Nav2 PGM.
Nav2 tuning and mission points do not change the saved-map artifact hashes.

The current sentry profile declares these required mission roles:

```text
red_home, blue_home, objective
```

Keep both alliance homes in one map profile. The reference MCU code defines
`team_color=false` as red and `team_color=true` as blue. A future mission
executor can select the applicable home from that referee value. Do not add
mission execution or motion authorization to the profile resolver.

## Alternatives

- Do not continue to pass only a map name. It does not identify the robot or
  mount that made the map.
- Do not use one large ROS parameter file as the operator interface. ROS node
  namespaces expose implementation details and duplicate physical values.
- Do not select a profile automatically. The operator must make the deployed
  robot and map explicit.
- Do not accept a map after a failed identity check. A warning is not enough
  for localization or movement.

## Effects

- One command argument identifies the robot, Odin mount, map, and mission
  coordinates.
- A copied or changed map cannot silently run with a stale profile.
- A new robot or Odin mount needs a new profile, calibration, and map.
- Operator scripts take a profile path. They do not accept a map-name-only
  compatibility form.
- This decision does not authorize Nav2 goals or robot movement.
- A sealed map can be used for manual localization and planning before its
  mission roles are complete. Mission validation fails until every declared
  role has a checked point.

## Open risks

- The final competition footprint and Odin mount are not measured.
- Named mission points still need a planner check for footprint clearance.
- Operators need a controlled procedure to move a sealed deployment between
  Jetsons.
