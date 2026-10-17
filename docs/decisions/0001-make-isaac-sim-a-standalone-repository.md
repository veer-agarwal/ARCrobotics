# 0001: Make Isaac Sim a Standalone Repository

- Status: superseded by [0002](0002-repurpose-as-the-arc-simulator.md)
- Date: 2026-10-13

## Context

Simulation is moving to Isaac Sim as the primary simulator. A first prototype
lived in an `isaac_sim/` folder inside `controls_odin1_nav`. That folder was
never committed.

`controls_odin1_nav` is the navigation repository. Its simulation runs on
Gazebo Harmonic in a ROS 2 Humble container and must keep working.

The Sentry dimensions, the 2026 arena, and the swerve kinematics already exist
there:

- `sentry_sim/urdf/sentry_dims.xacro`: measured geometry and motor limits
- `sentry_sim/worlds/arc_arena.sdf`: the field as 157 boxes, no meshes
- `sentry_sim/sentry_sim/swerve_kinematics.py`: pure Python

The Gazebo simulation meets the robot stack at one bridge table,
`sentry_sim/config/gazebo_bridge.yaml`.

## Decision

Isaac Sim work lives in its own repository, `isaac_sim`, beside
`controls_odin1_nav`.

Read the Gazebo-side sources from the sibling checkout. Do not copy them.
`arc_isaac/paths.py` lists every file read. `sources.lock` records the commit
and a hash of each file. `scripts/check_sources.py` fails when one changes.
Commit the generated USD and the runtime parameters so the simulation runs
without the sibling. Reading the sibling is a build-time step only.

Author the assets as USD from those sources rather than importing the URDF.
Flattening `sentry.urdf.xacro` needs `xacro` and an ament index, and every
`<gazebo>` block, `<sensor>` and friction tag would have to be stripped first.

Reproduce the ROS interface at the Gazebo bridge table, not at `/cmd_vel`.
Isaac takes per-joint rate commands and publishes joint states, odometry, TF,
the clock and the sensors. `swerve_controller.py`, `wheel_odometry.py`,
`robot_state_publisher` and the Gazebo checkers then run unchanged.

Use the `arc_arena.sdf` world frame: origin at field centre, +X Red to Blue,
+Y toward the High Ground, floor top at z = 0.012.

Give the wheels sphere colliders with cylinder visuals.

Design for one robot. Pass a namespace through every prim path and topic name
so a second robot needs no restructuring, but do not build it.

## Alternatives

- Keep Isaac inside `controls_odin1_nav`. Rejected: Isaac is becoming the
  primary simulator and that repository is about navigation.
- Add `controls_odin1_nav` as a Git submodule. Rejected: an SSH submodule adds
  friction, and the whole navigation repository comes with it.
- Copy the source files in. Rejected: it forks the dimensions and the
  kinematics, and the two simulators drift without anyone noticing.
- Match the interface at `/cmd_vel`. Rejected: Isaac would need its own swerve
  controller, and the Gazebo controller and odometry nodes could not be reused.
- Cylinder wheel colliders. Rejected after measurement; see Effects.

## Effects

- `controls_odin1_nav` is unchanged. Nothing here writes to it.
- A change to `sentry_dims.xacro` or `arc_arena.sdf` reaches Isaac after
  `scripts/build_assets.sh`. The lock check reports when that is due.
- PhysX approximates a cylinder with a faceted hull. With cylinder wheels the
  Sentry yawed 14 to 24 degrees with no command while settling. With sphere
  wheels it holds (-5.250, 0.000, 0.0120) with 0.00 degrees of roll, pitch and
  yaw. The cost is a point contact; the wheelbase carries the roll moment.
- Only the `swerve` drivetrain ports. `mecanum` and `xdrive` need a
  body-frame friction direction that PhysX cannot express.
- The parity tests need the Humble simulation image from `controls_odin1_nav`.

## Open risks

- Isaac's bundled Humble libraries have not yet been run against the Humble
  container on domain 42.
- The RTX LiDAR API to build the Odin1 on is not yet chosen. In 6.1.0
  `isaacsim.sensors.rtx` is deprecated in favour of
  `isaacsim.sensors.experimental.rtx`.
- The camera is the 1.2 rad operator camera from `sentry.urdf.xacro`, as
  Gazebo publishes it. Neither it nor the auto-aim solver camera in
  `camera.yaml` is a calibration of the real Basler.
- `PhysxArticulationAPI` is applied at runtime because the schema registers
  only once an extension host is running. An asset loaded without
  `arc_isaac/scene.py` keeps PhysX defaults and the wheels jam on the chassis.
