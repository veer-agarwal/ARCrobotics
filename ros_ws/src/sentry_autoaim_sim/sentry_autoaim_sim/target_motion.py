"""The simulated target's pose over time: one authority for automatic trajectories and for manual
driving, and one place where a mode change happens.

aim_target_driver.py is the ROS wrapper around this class: it reads parameters, publishes the joint
commands and offers the reset service. Everything about what the target does, and about what a
transition between modes means, is here, with no ROS and no Gazebo, so each transition is unit-tested
(test/test_target_motion.py).

The rule: **choosing a mode starts it from the canonical base pose.** Pressing M or 1-5 stops the
target, puts it back where it spawned with the heading it spawned with, and starts the chosen mode from
phase 0. Nothing from before the switch survives it: no position, no accumulated yaw, no trajectory
phase, no manual velocity. Every demo therefore looks the same whatever was done before it, which is
what a mode key is for.

The base pose is not a constant here. It is `Trajectory.state(0.0)` for the parameters the launch gave
this node, which is exactly what autoaim_sim.launch.py writes into the spawned model's joints
(target_model.target_sdf initial_position), so there is one source for it.

The return to base is a commanded jump, which the joint position controllers follow at their velocity
limits (target_model.CMD_MAX). The trajectory phase therefore starts only after the target has had time
to travel back (`settle_time`), so a strafe does not begin sweeping while the target is still on its way
home. The yaw goal is always the equivalent of the base yaw nearest the current one, so a spin that wound
up 47 radians turns back by at most half a revolution instead of unwinding every turn.

Pause is the exception, and resets nothing: it freezes the target where it is and stops the trajectory
phase, and resuming continues the same sweep from the same place.
"""

import numpy as np

from sentry_autoaim_sim.geometry import wrap_angle
from sentry_autoaim_sim.params import TrajectoryClock
from sentry_autoaim_sim.target_model import CMD_MAX

# aim_target_driver.py's name for manual driving, and the controller's 'manual' mode.
MANUAL_KIND = 'keyboard'
SPIN_KIND = 'spin'
# Added to the time the joints need to travel back to base, so the trajectory starts from a target that
# has arrived rather than one still moving.
SETTLE_MARGIN_S = 0.15


class TargetMotion:
    """Where the target should be, from a trajectory or from manual commands.

    trajectory  a geometry.Trajectory; its kind is the current mode
    keyboard    a geometry.KeyboardTarget, which integrates manual Twist commands
    rebuild     rebuild(kind) -> Trajectory for a new mode, with that kind's parameters. The pose it
                is built around does not matter: it is re-anchored immediately.
    """

    def __init__(self, trajectory, keyboard, rebuild=None, sentry_position=None):
        self.trajectory = trajectory
        self.keyboard = keyboard
        self._rebuild = rebuild if rebuild is not None else (lambda kind: trajectory)
        self.clock = TrajectoryClock()
        self.paused = False
        # The canonical base pose: where the launch spawned the target, from the same parameters.
        x, y, _, yaw = trajectory.state(0.0)
        self.base_pose = (x, y, yaw)
        self.pose = self.base_pose
        self.origin_position = np.array([x, y], dtype=float)
        self.origin_yaw = float(yaw)
        self.start_time = None
        # Kept for the log line only: the base pose already faces the Sentry by construction.
        self.sentry_position = None if sentry_position is None else np.array(sentry_position, dtype=float)
        self.last_time = None

    # ---- state ------------------------------------------------------------------------------------
    @property
    def kind(self):
        return self.trajectory.kind

    @property
    def manual(self):
        return self.kind == MANUAL_KIND

    def start(self, now):
        """The run starts: the trajectory phase begins here."""
        self.clock.start(now)
        self.start_time = now

    def base_pose_from(self, pose):
        """The base pose expressed for a target currently at `pose`: the same position, and the base
        yaw as the equivalent angle nearest the current one, so the turn home is at most half a
        revolution however many turns a spin accumulated."""
        return (self.base_pose[0], self.base_pose[1], self.nearest_turn(self.base_pose[2], pose[2]))

    def settle_time(self, pose):
        """How long the joints need to travel from `pose` back to base, at their velocity limits."""
        target = self.base_pose_from(pose)
        return SETTLE_MARGIN_S + max(abs(target[0] - pose[0]) / CMD_MAX['x'],
                                     abs(target[1] - pose[1]) / CMD_MAX['y'],
                                     abs(target[2] - pose[2]) / CMD_MAX['yaw'])

    def nearest_turn(self, goal, yaw):
        """`goal` expressed as the equivalent angle nearest `yaw`, so the turn is at most half a
        revolution however many turns the yaw has accumulated."""
        return yaw + wrap_angle(goal - yaw)

    # ---- transitions ------------------------------------------------------------------------------
    def anchor(self, pose, now, settle=0.0):
        """Make the current trajectory start from `pose`, `settle` seconds from `now`.

        Until then the phase is 0, so the commanded pose stays at `pose`: that is the target travelling
        home, not a trajectory already running.
        """
        x, y, yaw = pose
        self.origin_position = np.array([x, y], dtype=float)
        self.origin_yaw = float(yaw)
        self.start_time = now + settle
        self.trajectory.center0 = self.origin_position.copy()
        self.trajectory.yaw0 = self.origin_yaw
        if self.clock.t0 is not None:
            self.clock.restart(self.start_time)

    def set_mode(self, kind, now):
        """Enter `kind` from the canonical base pose.

        Choosing a mode is a deliberate "start this from the beginning": the target stops, returns to
        base with its base heading, every trace of the previous mode is dropped (manual velocity, body
        yaw, trajectory phase) and the new mode begins at phase 0. Asking for the mode that is already
        running does the same, so a mode key always re-arms the demo.

        Returns True when the mode itself changed, for the caller's log.
        """
        changed = kind != self.kind
        self.trajectory = self._rebuild(kind)
        self.paused = False          # a mode key is never frozen; P is the only thing that freezes
        self.return_to_base(now)
        return changed

    def return_to_base(self, now):
        """Stop the target, put it back at the base pose, and restart the trajectory phase so it begins
        once the target has had time to get there."""
        pose = self.base_pose_from(self.pose)
        settle = self.settle_time(self.pose)
        self.hand_to_keyboard(pose, now)
        self.pose = pose
        self.anchor(pose, now, settle=settle)
        return settle

    def hand_to_keyboard(self, pose, now):
        """Give the manual integrator a pose and no velocity, with its clock up to date (so the first
        step after a long automatic stretch does not integrate that whole stretch)."""
        self.keyboard.x, self.keyboard.y, self.keyboard.yaw = pose
        self.keyboard.velocity = (0.0, 0.0, 0.0)
        self.keyboard.command_time = None
        self.keyboard.time = now

    def set_paused(self, paused, now):
        """Hold the target still (automatic: the phase stops, so resuming continues the same sweep).
        Returns True when it changed."""
        paused = bool(paused)
        if paused == self.paused:
            return False
        self.paused = paused
        if paused and self.manual:
            self.keyboard.command(now, 0.0, 0.0, 0.0)
        return True

    def reset(self, now):
        """R: put the target back at base with no velocity and the phase restarted, keeping the mode.
        Nothing about the Sentry is touched. This is what a mode key does, without the mode change."""
        return self.return_to_base(now)

    # ---- commands and output ----------------------------------------------------------------------
    def command(self, now, vx, vy, wz):
        """A manual Twist. Accepted only in manual mode and only while not paused, so an automatic
        trajectory can never be fought by a stale manual command. Returns True when it was accepted."""
        if not self.manual or self.paused:
            return False
        self.keyboard.command(now, vx, vy, wz)
        return True

    def step(self, now):
        """(x, y, yaw) to command at simulation time `now`."""
        self.last_time = now
        if self.manual:
            if self.paused:
                self.keyboard.command(now, 0.0, 0.0, 0.0)
            x, y, yaw = self.keyboard.step(now)
        else:
            phase = self.clock.advance(now, self.paused)
            x, y, _, yaw = self.trajectory.state(0.0 if phase is None else phase)
        self.pose = (x, y, yaw)
        return self.pose

    def phase(self, now):
        """The trajectory phase, for logging and tests; None before the run starts."""
        if self.start_time is None or self.clock.t0 is None:
            return None
        return max(0.0, now - self.clock.t0 - self.clock.paused_total)
