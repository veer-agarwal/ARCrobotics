# 0034: A Solid Four-Plate Opponent on Force-Limited Joints

- Status: proposed
- Date: 2026-10-19
- Extends: 0033

## Context

The combined simulation (one world, one Sentry, the Odin1 nav sim and the auto-aim pipeline together)
aimed at a single armor plate on a chassis box that moves through anything. A second robot was wanted
instead: a light, sensor-free opponent with four plates that the auto-aim tracks, driven from the same
keyboard as the Sentry, able to spin like a real robot dodging, and solid, so walls and the Sentry stop
it.

CV_Detection's robot estimator models four plates around a spin axis (`robot_estimator.armor_radius_m`
0.26, `armor_count` 4), so a one-plate target leaves its spinning-robot model unexercised (0033, open
risks).

Two ways to move a solid body were considered for Gazebo Harmonic (gz-sim 8, DART):

- VelocityControl on a free body. It writes the body's velocity every step, so the body behaves like an
  unlimited force: it shoves the Sentry instead of being stopped by it. Its commands are in the body
  frame, so "translate while spinning" curves.
- The target's own joint chain (world -> prismatic x -> prismatic y -> revolute yaw) with a collision
  box, driven by joint velocity commands with finite effort limits. DART applies a joint's effort limit
  to its velocity command (sentry_sim/docs/DETAILS.md), as the Sentry's wheels already rely on.

## Decision

Robot 2 (`sentry_autoaim_sim/robot_model.py`, `autoaim_sim.launch.py target:=robot`) keeps the
world-anchored x / y / yaw chain and adds:

- a 0.56 x 0.56 x 0.22 m collision box, 4 cm above the floor, friction 0.3;
- gz JointController in velocity mode on `/aim_target/{x,y,yaw}_vel`, effort limits 100 N (x, y) and
  30 N*m (yaw): a wall always wins, a standing Sentry (about 190 N of tyre grip) is not pushed, a
  driving Sentry pushes robot 2;
- four plates laid out by `geometry.TargetGeometry` (0.26 m, 15 deg lean, all at the plate height, armor
  number 3), each a per-index copy of the plate model publishing its own world pose
  (`/aim_target/plate_<i>/pose`), so the ground truth stays the simulator's own state (0033).

`aim_target_driver.py target:=robot` follows the commanded pose (trajectory or keyboard) with feedback
from `/aim_target/joint_states` (`target_motion.VelocityTracker`), keeps a manual reference within 0.15 m
of the measured pose, and publishes zeros when the joint states stop. Manual commands also arrive in the
world frame (`/aim_target/cmd_vel_world`), and `~/take_over` hands the target to manual driving where it
is.

The ground-truth detector, the armor truth and the metrics take a list of plate topics; with one topic
they behave exactly as before. The combined sim uses robot 2; `autoaim_sim.launch.py` (and so
`run-autoaim.sh`) keeps the single plate by default, so scored runs stay comparable.

## Alternatives

- **VelocityControl on a free body**: rejected for the reasons above.
- **A second Sentry**: needs every Gazebo topic and TF frame prefixed per robot first, and two Odin1
  lidars and cameras slow the simulation on WSL2. Kept for the multi-robot work (namespace groundwork in
  `sentry_sim/namespacing.py`).
- **Wheeled physics (MecanumDrive)**: a real wheeled robot with gravity, more than a light opponent needs.
- **Keep JointPositionController with a collision box**: position targets keep moving into a wall, so the
  robot lurches when released; velocity commands with a lead limit do not.

## Effects

- Robot 2 runs at a fixed height: ramps and decks stop it like walls. Its box is square, so how far it
  gets into a corner depends on its heading.
- In the combined sim a "hit" is a hit on any plate, and the aim error is to the nearest plate.
- The controller (`autoaim_control.py`) drives both robots at once: W/A/S/D the Sentry, I/J/K/L robot 2
  (world frame), the arrow keys spin it.
- Five more 200 Hz bridge topics in a robot run.

## Open risks

- A crashed driver leaves the last joint velocity running (JointController has no timeout); walls bound
  it.
- Adjacent plates are 0.368 m apart, just outside the tracker's 0.35 m association gate.
- The effort limits are not a model of a real robot's drivetrain; they only make the contacts sensible.
