"""State machine of the one interactive controller for a running auto-aim simulation.

scripts/autoaim_control.py is the thin ROS and terminal wrapper; everything that decides what happens
when a key is pressed lives here, with no ROS and no terminal, so it is unit-tested
(test/test_control.py).

Two actors, one keyboard:

  Sentry   geometry_msgs/Twist on /cmd_vel, exactly what sentry_sim's drive_teleop.py publishes. Its
           ramping and key handling are reused from that script (DriveLogic), not reimplemented.
  Target   geometry_msgs/Twist on /aim_target/cmd_vel while the target is in manual mode, plus the
           trajectory and pause of aim_target_driver.py, which it sets as parameters.

Who may move the target is the part worth being careful about. aim_target_driver.py is the only
publisher of the target's joint commands, and it reads /aim_target/cmd_vel only while its trajectory is
'keyboard'. This state machine adds a second guarantee on top of that one: it publishes a target Twist
only in manual mode, and when it leaves manual mode it sends zeros first. So automatic motion and manual
driving cannot both be moving the target, whichever order the keys are pressed in.

The inactive actor keeps being published while it decelerates to zero, so switching actors does not
leave a robot coasting.

Three rules keep the transitions predictable:

  TAB changes only which actor the keys reach. It never changes the target's mode, its pause state or
  its trajectory, and it works from every target state.
  The mode keys change only the target. They never move the keyboard to another actor, so WASD stays
  where it was put. While the target is in an automatic mode, WASD simply does not reach it, and the
  status block says so.
  Manual means manual: M puts the target in manual AND clears a pause, so taking the target by hand
  always works immediately, including out of a paused spin.

Entering an automatic mode starts it from the target's current pose at phase 0; that happens in
aim_target_driver.py (target_motion.TargetMotion), so a mode switch never makes the target travel back
to where it spawned.
"""

ACTOR_SENTRY = 'sentry'
ACTOR_TARGET = 'target'
ACTORS = (ACTOR_SENTRY, ACTOR_TARGET)

# Target modes, as this controller names them. MANUAL is aim_target_driver.py's 'keyboard' trajectory.
MANUAL = 'manual'
AUTO_MODES = ('static', 'constant', 'strafe', 'circle', 'spin')
TARGET_MODES = (MANUAL,) + AUTO_MODES
DRIVER_KIND = {MANUAL: 'keyboard'}
MODE_KEYS = {'m': MANUAL, '1': 'static', '2': 'constant', '3': 'strafe', '4': 'circle', '5': 'spin'}
# Zero target commands sent after leaving manual mode, so the driver's integrator stops before the
# automatic trajectory takes over (its command timeout would do it a little later anyway).
FLUSH_TICKS = 3
# What take_requests() returns, for the node to carry out.
PARAM = 'param'                 # (PARAM, name, value) -> set it on aim_target_driver
RESET_TARGET = 'reset_target'   # (RESET_TARGET,)       -> call its reset service

HELP = """\
keys
  TAB      switch the actor WASD drives: Sentry <-> Target. Nothing else changes
  W/S A/D  forward/back, strafe left/right    Q/E rotate    Shift+key boost
  SPACE    stop the active actor now (velocity only; poses are not touched)
  P        pause / resume: freezes the target where it is, resets nothing, and resumes the same
           sweep from the same place
  M        target to manual driving, from the base pose, and clear a pause
  M, 1-5   choose what moves the target. Each one puts it back at its base pose and heading first,
           then starts from phase 0: 1 static  2 constant  3 strafe  4 circle  5 spin. Pressing the
           mode it is already in restarts it the same way
  R        reset the TARGET to its spawn pose: zero velocity, phase 0, same mode. The Sentry is not
           touched, nothing is respawned and the Gazebo world is not reset
  C        chase / free camera in the Gazebo GUI
  H        this help                          ESC quit (both actors are stopped first)
not here, on purpose
  gimbal_mode and the auto-aim stack are launch-time: gimbal_mode selects the yaw joint in the spawned
  robot model, and switching it would desync the emulator, the detector and the scorer. Restart the run
  with gimbal_mode:=tracking / enable_autoaim:=false instead.
  There is no Sentry reset and no world reset. The Sentry is physics-driven, so teleporting it mid-run
  leaves its wheels turning; stop it with SPACE. Gazebo's own world reset (Ctrl+R in its window) also
  resets simulation time, which desyncs the aim stack and the scorer: do not use it during a run."""


# ---- terminal input -----------------------------------------------------------------------------------
# Named keys tokenize() returns for the arrow keys; every other key is its one-character string.
KEY_UP, KEY_DOWN, KEY_RIGHT, KEY_LEFT = 'UP', 'DOWN', 'RIGHT', 'LEFT'
ARROW_KEYS = (KEY_UP, KEY_DOWN, KEY_RIGHT, KEY_LEFT)
_ARROW_FINAL = {'A': KEY_UP, 'B': KEY_DOWN, 'C': KEY_RIGHT, 'D': KEY_LEFT}
ESC = '\x1b'


def tokenize(buffer, final=False):
    """Split what the terminal sent into keys. Returns (keys, rest).

    keys  one-character strings, and KEY_UP / KEY_DOWN / KEY_RIGHT / KEY_LEFT for the arrows. A terminal
          sends an arrow as an escape sequence: CSI, ESC [ then parameter bytes, intermediate bytes and a
          final byte (ESC [ A, or ESC [ 1 ; 2 A with Shift), or SS3, ESC O A. Every other escape sequence
          (function keys, Home, Alt+key) is dropped. ESC on its own is the Esc key.
    rest  an escape sequence cut off at the end of the buffer, to be completed by the next read. With
          final=True nothing more is coming: a lone ESC there is the Esc key and a cut-off sequence is
          dropped.
    """
    keys = []
    i, n = 0, len(buffer)
    while i < n:
        char = buffer[i]
        if char != ESC:
            keys.append(char)
            i += 1
            continue
        if i + 1 == n:                          # ESC last: Esc, or the start of a sequence
            if final:
                keys.append(ESC)
                return keys, ''
            return keys, buffer[i:]
        kind = buffer[i + 1]
        if kind == '[':                         # CSI: parameters 0x30-0x3F, intermediates 0x20-0x2F
            j = i + 2
            while j < n and '\x30' <= buffer[j] <= '\x3f':
                j += 1
            while j < n and '\x20' <= buffer[j] <= '\x2f':
                j += 1
            if j == n:
                return (keys, '') if final else (keys, buffer[i:])
            if buffer[j] in _ARROW_FINAL:
                keys.append(_ARROW_FINAL[buffer[j]])
            i = j + 1
        elif kind == 'O':                       # SS3: one final byte
            if i + 2 == n:
                return (keys, '') if final else (keys, buffer[i:])
            if buffer[i + 2] in _ARROW_FINAL:
                keys.append(_ARROW_FINAL[buffer[i + 2]])
            i += 3
        elif kind == ESC:                       # Esc pressed twice: the first one is a key
            keys.append(ESC)
            i += 1
        else:                                   # Alt+key: dropped, so Alt+W does not quit
            i += 2
    return keys, ''


def driver_kind(mode):
    """The aim_target_driver.py trajectory for one of this controller's target modes."""
    return DRIVER_KIND.get(mode, mode)


def mode_of_kind(kind):
    """The controller's target mode for an aim_target_driver.py trajectory."""
    for mode, driver in DRIVER_KIND.items():
        if driver == kind:
            return mode
    return kind if kind in TARGET_MODES else MANUAL


class ControlState:
    """Active actor, target mode, pause, and the velocity of both actors.

    `logic_factory()` returns one key-state-and-ramping object per actor (sentry_sim's DriveLogic): it
    needs press(char, now) -> 'quit' | 'camera' | None, target(now), step(now, dt) -> (vx, vy, wz),
    `keys` and `velocity`.
    """

    def __init__(self, logic_factory, target_mode=MANUAL, paused=False):
        self.active = ACTOR_SENTRY          # deterministic: the Sentry is what a demo drives first
        self.target_mode = target_mode if target_mode in TARGET_MODES else MANUAL
        self.paused = bool(paused)
        self.logic = {actor: logic_factory() for actor in ACTORS}
        self.requests = []                  # (parameter, value) for aim_target_driver.py
        self.flush = 0                      # remaining zero target commands to send
        self.message = ''                   # one line of feedback for the status block

    # ---- keys ---------------------------------------------------------------------------------------
    def press(self, char, now):
        """Handle one character. Returns 'quit', 'help', 'camera' or None."""
        if char == '\t':
            self.switch_actor()
            return None
        lowered = char.lower()
        if lowered == 'p':
            self.set_paused(not self.paused)
            return None
        if lowered in MODE_KEYS:
            self.set_target_mode(MODE_KEYS[lowered])
            return None
        if lowered == 'r':
            self.reset_target()
            return None
        if lowered == 'h' or char == '?':
            return 'help'
        return self.logic[self.active].press(char, now)

    def switch_actor(self):
        """Give the keyboard to the other actor; the one left behind decelerates to zero."""
        self.stop(self.active)
        self.active = ACTOR_TARGET if self.active == ACTOR_SENTRY else ACTOR_SENTRY
        self.message = f'driving {self.active}'

    def set_target_mode(self, mode):
        """Change what moves the target. The active actor is never changed here: TAB owns that."""
        if mode not in TARGET_MODES:
            return
        # Asking for the mode that is already running still resets the target: a mode key means "start
        # this from the beginning", which is what makes a demo repeatable.
        self.target_mode = mode
        self.stop(ACTOR_TARGET)
        self.flush = FLUSH_TICKS            # stop the driver's integrator before the new mode runs
        self.requests.append((PARAM, 'trajectory', driver_kind(mode)))
        if self.paused:
            self.set_paused(False)          # a mode key is never frozen; only P freezes
        self.message = f'target {mode}, from the base pose'

    def set_paused(self, paused):
        self.paused = bool(paused)
        if self.paused:
            self.stop(ACTOR_TARGET)
        self.requests.append((PARAM, 'paused', self.paused))
        self.message = 'target paused (same phase on resume)' if self.paused else 'target resumed'

    def reset_target(self):
        """Send the target back to its spawn pose. Velocity and phase only; no model is respawned."""
        self.stop(ACTOR_TARGET)
        self.flush = FLUSH_TICKS
        self.requests.append((RESET_TARGET,))
        self.message = 'target reset to its spawn pose (the sentry is untouched)'

    def stop(self, actor):
        """Drop the held keys and the ramped velocity of one actor."""
        logic = self.logic[actor]
        logic.keys.clear()
        logic.velocity = [0.0, 0.0, 0.0]

    def stop_all(self):
        for actor in ACTORS:
            self.stop(actor)

    # ---- output -------------------------------------------------------------------------------------
    def step(self, now, dt):
        """{actor: (vx, vy, wz)} to publish. The target is None when nothing may drive it manually, so
        the caller publishes nothing and the trajectory keeps the target to itself."""
        velocities = {actor: tuple(self.logic[actor].step(now, dt)) for actor in ACTORS}
        if self.target_mode != MANUAL or self.paused:
            if self.flush > 0:
                self.flush -= 1
                velocities[ACTOR_TARGET] = (0.0, 0.0, 0.0)
            elif self.paused and self.target_mode == MANUAL:
                velocities[ACTOR_TARGET] = (0.0, 0.0, 0.0)   # hold still, keep publishing zeros
            else:
                velocities[ACTOR_TARGET] = None
        return velocities

    def take_requests(self):
        """The parameter changes to send to aim_target_driver.py, oldest first."""
        requests, self.requests = self.requests, []
        return requests

    # ---- status -------------------------------------------------------------------------------------
    def status(self, gimbal_mode='', extra=''):
        """The status block, as a list of lines."""
        velocities = {actor: tuple(self.logic[actor].velocity) for actor in ACTORS}
        scale = self.logic[self.active].scale
        lines = [
            'AUTOAIM SIM CONTROL',
            '',
            f'Active actor:  {self.active.upper()}   (speed x{scale:.2f})',
            f'Target mode:   {self.target_mode.upper()}',
            f'Target paused: {"YES" if self.paused else "NO"}',
            f'Gimbal:        {gimbal_mode.upper() or "?"} (launch-time)',
            '',
            '          vx      vy      wz',
            '  Sentry  {:+.2f}   {:+.2f}   {:+.2f}{}'.format(
                *velocities[ACTOR_SENTRY],
                '   <- WASD' if self.active == ACTOR_SENTRY else ''),
            '  Target  {:+.2f}   {:+.2f}   {:+.2f}{}'.format(
                *velocities[ACTOR_TARGET], self.target_note()),
            '',
            'TAB actor | P pause | M manual | 1-5 trajectory | H help | ESC exit',
        ]
        if extra:
            lines.append(extra)
        lines.append(self.message or '')
        return lines

    def target_note(self):
        """Why the target is or is not listening to the keys."""
        if self.target_mode != MANUAL:
            return f'   ({self.target_mode} drives it; M for manual)'
        if self.paused:
            return '   (paused; P to resume)'
        return '   <- WASD' if self.active == ACTOR_TARGET else ''
