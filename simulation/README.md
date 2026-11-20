# simulation/

ArcSim's simulator packages: the ROS 2 workspace source that `./arc` builds into
`workspace/` inside the `arc-sim:humble` image, together with production CV and Controls packages from the selected read-only
checkout (Stable pins or Local Development).

Both packages came from `controls_odin1_nav` (branch `combined-sim`, commit
`e496d03`) with their full history; see `docs/MIGRATION.md`. Their package names
and file layout are unchanged on purpose, so `ros2 launch` / `ros2 run` names,
their own tests and a diff against the fallback copy all still work.

| Package | What |
|---|---|
| `sentry_sim` | Gazebo world (ARC 2026 arena, test arena), the Sentry model, simulated Odin1 LiDAR and IMU, the swerve virtual MCU, ground-truth odometry, teleop, live checkers |
| `sentry_autoaim_sim` | the four-plate opponent, trajectories, the unified controller, the virtual Type C gimbal board, armor truth, the ideal (ground-truth) detector, aim metrics and truth evaluation, the combined launch |

## Ownership map

Current responsibilities. No package split is required to operate or extend these integrations.

| Area | Current files |
|---|---|
| `worlds/` | `sentry_sim/worlds/` (`arc_arena.sdf`, `arc_sentry_tournament.sdf`, `test_arena.sdf`, `make_arena.py`), `sentry_sim/models/armor_plate/` |
| robot model | `sentry_sim/urdf/`, `sentry_sim/meshes/`, `sentry_sim/scripts/{build_model,gen_visuals,gen_wheel_meshes,import_cad_meshes}.py` |
| `virtual_hardware/` (behind the real robot's boards) | chassis: `sentry_sim/scripts/swerve_controller.py`, `sentry_sim/sentry_sim/swerve_kinematics.py`; gimbal: `sentry_autoaim_sim/scripts/typec_gimbal_emulator.py`, `sentry_autoaim_sim/sentry_autoaim_sim/typec.py`, `config/typec_sentry*.yaml` |
| sensors | `sentry_sim/urdf/odin1.urdf.xacro`, `sentry_sim/config/gazebo_bridge.yaml` |
| `opponents/` | `sentry_autoaim_sim/sentry_autoaim_sim/{robot_model,target_model,target_motion}.py`, `scripts/aim_target_driver.py`, `config/robot_bridge.yaml` |
| `truth/` (validation only, never a production input) | `sentry_autoaim_sim/sentry_autoaim_sim/truth.py`, `scripts/{armor_truth_publisher,gt_armor_detector,aim_metrics,aim_truth_eval}.py`, ground-truth odometry in `sentry_sim/urdf/sentry.urdf.xacro` |
| controller | `sentry_autoaim_sim/scripts/autoaim_control.py`, `sentry_autoaim_sim/sentry_autoaim_sim/control.py`, `sentry_sim/scripts/drive_teleop.py` |
| `checks/` | `sentry_sim/scripts/{smoke_check,check_odin1_cloud,check_part2_interfaces}.py`, `sentry_autoaim_sim/scripts/check_*.py` |
| launch | `sentry_sim/launch/sim.launch.py`, `sentry_autoaim_sim/launch/{autoaim_sim,combined_sim}.launch.py` |
| combat | Optional RMOSS plugin in `sentry_sim/third_party/`, launch support in `sentry_sim/shooting.py`; referee rules remain absent |

`arc_hardware/` is ArcSim's own hardware layer (P2, `docs/PARITY.md`):
`virtual_mcu.py` / `vmcu.py`, the chassis MCU behind the production adapter's
serial port, which decodes with the production protocol module, read-only from `deps/`; and
`fault_relay.py` / `faults.py`, the fault injection between simulated hardware
and production consumers. `arc_checks/` holds the `./arc parity` live checkers.
Neither is a ROS package. Both run from source in the container.

`arc_dashboard/` is ArcSim's own: the telemetry and bounded-control dashboard bridge
(`dashboard_bridge.py`, started by `./arc up`) and its pure-Python state
(`dashboard_state.py`). It is not a ROS package, so colcon ignores it; it runs
from source in the built workspace.

The production stack stays outside this directory: CV_Detection's tracker,
processor and solver are built from `deps/CV_Detection`; mapping, Nav2, serial
adapters and mission code stay in the selected `controls_odin1_nav` checkout.
