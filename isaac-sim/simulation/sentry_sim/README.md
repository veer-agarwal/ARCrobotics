# sentry_sim

ArcSim's ROS 2 Humble / Gazebo Harmonic robot and world package. Build and launch
through the repository root's `./arc`; see [Quickstart](../../QUICKSTART.md).
Do not copy it into a separate host workspace or use the old Controls launchers.

## Responsibilities

- Sentry model, CAD visuals, swerve motors and optional alternative drivetrains.
- ARC arena and test arena, Gazebo/ROS bridges, GPU LiDAR, IMU and operator camera.
- Motor controller and wheel odometry; the production MCU adapter and ArcSim
  virtual MCU are composed by the host backend.
- Production autonomy launch composition and explicit ideal Odin-output emulator.
- XML match strategy and BehaviorTree.CPP executor; see
  [strategy authoring and tests](../../docs/XML_STRATEGY.md).
- Optional attributed RMOSS ProjectileShooter, configured by the existing build.

`jetson_autonomy` runs production mapping and Nav2, with the production planar
frame converter consuming emulated Odin output. Other scenarios can use direct
Gazebo odometry. Neither path validates physical Odin SLAM.

## Entry points

```bash
./arc                          # dashboard: driving, map, POV, navigation
./arc up scenarios/sentry_solo.yaml --drive
./arc check --autonomy          # build, live navigation checks, evidence, shutdown
./arc check --hardware          # consolidated serial/sensor/shot acceptance
./arc test                     # package tests inside Docker
./arc down
```

Run these from the repository root. For AGX setup and current limitations use
Quickstart and [Current status](../../CURRENT_STATUS.md); AGX acceptance is pending.

## Model development

[DETAILS.md](docs/DETAILS.md) documents launch arguments, frames, dynamics, CAD
regeneration and standalone model tools. These tools are retained for distinct
engineering uses, not offered as another team launcher. `wasd_teleop.py` has
legacy bindings and gimbal-pitch/latch behavior; normal team controls use the
ArcSim dashboard or `./arc control`. Never run standalone publishers alongside Nav2.

`gazebo_bridge.launch.py` loads `config/gazebo_bridge.yaml`; do not launch a second
bridge. [DEMO.md](docs/DEMO.md) is a short dashboard demonstration walkthrough.
