# 0033: Publish Simulation Ground Truth as an Identified Array

- Status: proposed
- Date: 2026-10-05
- Extends: 0031

## Context

The simulation evaluates CV_Detection's tracker, predictor and solver. Until now the only exact
reference was the plate pose the armor_plate model publishes on `/aim_target/plate_pose`
(`nav_msgs/Odometry`), which `aim_metrics.py` and `gt_armor_detector.py` read. That is one unnamed
pose. It cannot say which robot or which panel it describes, so a second panel or a second robot needs
a new topic each.

An audit of UCSD's TR-Simulation found their strongest idea is a ground-truth-first simulation: the
simulator publishes exact poses, and the perception stack is measured against them. Their
implementation names a fixed set of robot slots in the message, so a fifth robot or a fifth panel
changes the message.

Gazebo already publishes TF for every link of our robot, and `/robot/odometry` is ground truth, so
chassis, turret, camera and LiDAR poses need nothing new.

Our workspace cannot gain a message package cheaply: `scripts/run-autoaim.sh` builds with
`--base-paths src/sentry_sim src/sentry_autoaim_sim` and the two CV_Detection packages, so a new
interface package would not be found. Generating messages inside `sentry_autoaim_sim` would collide
with the Python module of the same name that the package already installs.

## Decision

Publish armor-panel ground truth as `vision_msgs/msg/Detection3DArray` on `/sim/armor_truth`, one
`Detection3D` per panel:

- `id` is `<robot>/armor_<index>`, stable and unique.
- `results[0].hypothesis.class_id` is `<team>:<armor_number>`, with score 1.0.
- `bbox.center` is the panel pose in the world frame, in CV_Detection's plate convention.
- `bbox.size` is the plate body size, read from `armor_plate/model.sdf`.
- `header.stamp` is the simulation time of the pose it carries.

Panels and robots are entries, never fields, so the message does not change when the scene grows. The
source stays the pose Gazebo publishes; `armor_truth_publisher.py` only identifies and reshapes it.

`vision_msgs` is a run-time dependency, not a build one. `autoaim_sim.launch.py` leaves the truth nodes
out, with a warning, when it is not installed.

`aim_truth_eval.py` measures the production aim solution against that array in degrees and in metres.
`aim_metrics.py` keeps its role as the scorer that writes the CSVs.

## Alternatives

- A custom message package. Rejected for now because `run-autoaim.sh` would not find it, and that file
  is the native workflow.
- Messages inside `sentry_autoaim_sim`. Rejected: the generated Python module would take the name of
  the package's own module.
- `geometry_msgs/PoseArray` plus a second topic for the identities. Rejected: two topics that must stay
  in step.
- Reusing `cv_auto_aim_interfaces/Armors`. Rejected: it is CV_Detection's detection interface in the
  camera frame. Truth is not a detection, and the simulation must not shape the production interface.
- Fixed robot and panel fields, as in the audited simulator. Rejected: the message would change every
  time the scene grows.

## Effects

- Any validator, plot or test can read exact panel poses without the perception stack.
- The aim error is reported in metres at the plate as well as in degrees.
- The simulated target still carries one armor panel. The array has one entry; the simulation does not
  publish panels that are not in Gazebo.
- A native host needs `ros-$ROS_DISTRO-vision-msgs` for the truth nodes. The Docker image installs it.

## Open risks

- `selected_slot` from the solver and the truth panel index are different index spaces while the target
  has one panel and CV_Detection's estimator models four. Both are reported; neither is judged.
- Giving the target four panels would change every scored run and the trajectory envelope, so it is a
  separate decision.
