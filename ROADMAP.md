# Roadmap

Keep one ArcSim dashboard, Gazebo world and clock. Reuse production Controls/CV
and attributed RMOSS components. Current evidence is in [CURRENT_STATUS.md](CURRENT_STATUS.md).

## Next engineering milestones

1. **Close existing acceptance:** complete serial gimbal timing/aim and physical
   shooting checks; verify Local Development with a selected production checkout;
   exercise click navigation, gamepad, reset and recording in the live workspace.
2. **Qualify production autonomy on AGX:** native ARM64 build, GPU LiDAR/camera,
   obstacle navigation and stopping. Then quantify performance and sensor-noise
   robustness. Preserve the passing development-host baseline.
3. **Real localization and camera CV:** establish a supported Odin estimator input
   boundary and saved-map relocalization; provide rendered images to the actual
   production detector with a supported inference backend. Changes in production
   repositories require their own review. Never call Gazebo truth localization.
4. **Playable practice match:** connect physical armor impacts to one authoritative
   referee state, approved HP/ammo/heat/rule values, match phases and safe firing.
   Extend the existing XML match strategy beyond patrol/retreat with explicit
   tactical and firing interfaces. See [XML strategy](docs/XML_STRATEGY.md).
5. **Multiple robots:** namespace topics/TF and compose independently controlled
   robots in the same world, then add opponents that navigate and shoot.

## Acceptance still to define

- Numeric aim-error and hit-fraction requirements; physical motor/feedback logs
  for fitting the virtual gimbal and chassis.
- Official rules and remote-control mapping from the owning teams. Browser
  gamepad practice exists; it does not establish DT7 hardware parity.
- Full-arena navigation from `red_start` to `(4.2, -2.6, yaw=0)`, including goal
  error and collision clearance. The test-arena route does not prove this route.
- Production planar-frame output error/timestamp behavior at the explicit Odin
  boundary, separately from any physical estimator validation.

## Maintenance boundaries

Keep the original Controls simulator fallback until a separately reviewed cutover.
Keep CAD generators, standalone model tools, interface checks and benchmark tools
that serve distinct purposes. Avoid new wrapper launchers and speculative package
splits. Browser 3D and alternative engines are deferred; Gazebo is the maintained
runtime and the initial main 3D view.
