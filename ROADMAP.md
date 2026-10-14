# Roadmap

Isaac Sim is becoming the primary simulator. This file records the phases and
the gaps already known, so nobody rediscovers them.

## Hardware assumption

Treat **one fully simulated robot** as the safe target. Current estimates say
neither the development workstation nor the Game Lab machine may run more than
one robot with sensors and physics at acceptable speed.

This is an assumption about our hardware, not a limit of Isaac Sim. Phase 0
measures it. Until it is measured:

- optimise for one Sentry
- record VRAM, real-time factor, and the cost of each sensor
- keep code ready for more robots: every prim path and topic name takes a
  namespace, which is empty today
- keep future opponents scripted and sensor-free

## Phases

| Phase | Goal | State |
|---|---|---|
| 0 | Feasibility: one robot; measure VRAM, real-time factor, LiDAR rate, hardware limits | folded into Phase 1 instrumentation |
| 1 | Single-robot Gazebo parity | **in progress** |
| 2 | Auto-aim parity: existing tracker, processor, solver; then the real detector on simulated images | |
| 3 | Shooting and referee | |
| 4 | Multi-robot, only if Phase 0 numbers allow | |
| 5 | Synthetic training data; Jetson and hardware in the loop | |
| 6 | Decide what Gazebo is still for | |

## Phase 1

In scope: one Sentry, the 2026 arena, stable primitive collision, chassis
movement, an RGB camera, the Odin1 LiDAR, odometry and TF, `/clock`, ROS
interface parity with the Gazebo simulation, and instrumentation for VRAM,
real-time factor and sensor rates.

Out of scope: auto-aim, the real detector, shooting, the referee, multi-robot
battles, RL, synthetic data.

Steps:

1. Standalone repository, sources lock, unit tests. **Done.**
2. Odin1 links on the Sentry asset (**done**); simulator test tier.
3. Performance monitor and benchmark matrix; physics-only baseline.
4. ROS layer, in contract order: `/clock`, joint commands and
   `/joint_states`, odometry and TF, camera, LiDAR, IMU.
5. Parity run with the Gazebo checkers: `scripts/run_parity.sh`, which passes
   against Gazebo today. See [INTERFACES.md](INTERFACES.md).

## Why parity is cheap

Veer's audit of the existing stack found:

- The navigation stack, the referee and mission packages, and the
  `CV_Detection` tracker, processor and solver do not depend on Gazebo.
- Gazebo-specific work is confined to `sentry_sim`, `sentry_autoaim_sim`, the
  Docker, config and script layer, and the Gazebo bridge.
- The simulator meets the robot stack at one bridge table.

So Isaac publishes that same table and the existing smoke and parity checks
are reused.

## Known gaps, in either simulator

- No projectiles, hit detection, damage, heat, ammo, or live referee. The
  existing referee publishes fixed values.
- The production detector expects Basler or RealSense input. It needs a ROS
  image backend before it can read simulated frames.
- The x86 TensorRT path may need updating for newer TensorRT APIs.
- The production model does not output full 3-D pose.
- Navigation configs have `use_sim_time: false`.
- Gazebo provides ground-truth odometry, not the real Odin localization
  interface.
- Topics are not namespaced for more than one robot.
