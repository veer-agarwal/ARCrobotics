"""State machine of the one interactive controller for a running auto-aim simulation.

scripts/autoaim_control.py is the thin ROS and terminal wrapper; everything that decides what happens
when a key is pressed lives here, with no ROS and no terminal, so it is unit-tested
(test/test_control.py, test/test_keys.py).

Two actors, one keyboard, each with its own keys, so both can be driven at once:

  Sentry    W/S A/D Q/E: geometry_msgs/Twist on /cmd_vel, exactly what sentry_sim's drive_teleop.py
            publishes. Its ramping and key handling are reused from that script (DriveLogic), not
            reimplemented.
  Target    I/K J/L U/O (robot 2, or the single plate): geometry_msgs/Twist on
            /aim_target/cmd_vel_world while the target is in manual mode, in the WORLD frame as seen from
            the Sentry's side (I away from the Sentry's start side, J to its left; mirrored for team
            blue), so a spinning robot 2 still drives straight. The arrow keys spin it like a spinning
            top: Left / Right start spinning counter-clockwise / clockwise, Up spins faster, Down stops.
            The target's trajectory and pause are aim_target_driver.py's parameters, which it sets.

Who may move the target is the part worth being careful about. aim_target_driver.py is the only
publisher of the target's joint commands, and it reads manual commands only while its trajectory is
'keyboard'. This state machine adds a second guarantee on top of that one: it publishes a target Twist
only in manual mode, and when it leaves manual mode it sends zeros first. So automatic motion and manual
driving cannot both be moving the target, whichever order the keys are pressed in.

Three rules keep the transitions predictable:

  The target's keys take it over. Pressing I/J/K/L/U/O or an arrow while the target follows a
  trajectory or is paused asks aim_target_driver.py to hand it over where it is (its take_over service)
  and puts it in manual mode, so the key works at once and nothing jumps.
  The mode keys change only the target. M and 1-5 restart the target from its base pose
  (target_motion.TargetMotion); P freezes it where it is and resumes the same sweep.
  Manual means manual: M puts the target in manual AND clears a pause.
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
# The target's keys, as the Sentry's DriveLogic understands them (case kept, so Shift still boosts).
TARGET_KEYS = {'i': 'w', 'k': 's', 'j': 'a', 'l': 'd', 'u': 'q', 'o': 'e'}
SENTRY_KEYS = frozenset('wasdqe')
# Zero target commands sent after leaving manual mode, so the driver's integrator stops before the
# automatic trajectory takes over (its command timeout would do it a little later anyway).
FLUSH_TICKS = 3
# What take_requests() returns, for the node to carry out.
PARAM = 'param'                 # (PARAM, name, value) -> set it on aim_target_driver
RESET_TARGET = 'reset_target'   # (RESET_TARGET,)       -> call its reset service
TAKE_OVER = 'take_over'         # (TAKE_OVER,)          -> call its take_over service
# Spinning top: the rates Up steps through (rad/s), and how fast the spin ramps (rad/s^2).
SPIN_LEVELS = (4.0, 6.0, 8.0, 10.0, 12.0)
SPIN_ACCEL = 8.0

HELP = """\
keys (both robots at once)
  W/S A/D Q/E  Sentry: forward/back, strafe left/right, rotate     Shift+key boost
  I/K J/L U/O  target (robot 2): away/toward, left/right as seen from the Sentry's side, turn
  Left/Right   target spins counter-clockwise / clockwise (spinning top)   Up faster   Down stop
  SPACE        stop both robots and the spin now (velocity only; poses are not touched)
  F            fire one physical projectile along the Sentry barrel (manual trigger)
  +/-          speed of both                     C chase / free camera in the Gazebo GUI
  P            pause / resume the target: freezes it where it is and resumes the same sweep
  M, 1-5       what moves the target: M manual, 1 static  2 constant  3 strafe  4 circle  5 spin.
               Each one puts it back at its base pose and heading first, then starts from phase 0.
               The target's keys take it over from any of them, where it is
  R            reset the TARGET to its spawn pose (the Sentry is untouched)
  H            this help                         ESC quit (both robots are stopped first)
not here, on purpose
  gimbal_mode, target (robot 2 or the plate) and the auto-aim stack are launch-time: they decide what is
  spawned and how the emulator, the detector and the scorer run. Restart the run to change them.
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


class SpinState:
    """The target's spinning-top rate: Left / Right start CCW / CW at the current level, Up raises the
    level (SPIN_LEVELS), Down stops. The rate ramps at SPIN_ACCEL, like a chassis spinning up."""

    def __init__(self):
        self.level = 0
        self.direction = 0              # +1 counter-clockwise, -1 clockwise, 0 stopped
        self.rate = 0.0                 # the ramped rate actually commanded (rad/s, CCW positive)

    def press(self, key):
        if key == KEY_LEFT:
            self.direction = 1
        elif key == KEY_RIGHT:
            self.direction = -1
        elif key == KEY_UP:
            self.level = min(self.level + 1, len(SPIN_LEVELS) - 1)
        elif key == KEY_DOWN:
            self.direction = 0

    @property
    def target(self):
        return self.direction * SPIN_LEVELS[self.level]

    @property
    def active(self):
        """Spinning, or still spinning down."""
        return self.direction != 0 or abs(self.rate) > 1e-9

    def step(self, dt):
        limit = SPIN_ACCEL * dt
        self.rate += max(-limit, min(limit, self.target - self.rate))
        if self.direction == 0 and abs(self.rate) < 1e-9:
            self.rate = 0.0
        return self.rate

    def stop(self):
        self.direction = 0
        self.rate = 0.0

    def describe(self):
        if not self.active:
            return f'off (Left/Right start it at {SPIN_LEVELS[self.level]:g} rad/s)'
        way = {1: 'CCW', -1: 'CW', 0: 'stopping'}[self.direction]
        return f'{way} {abs(self.rate):.1f} rad/s (level {SPIN_LEVELS[self.level]:g})'


class ControlState:
    """Target mode, pause, spin, and the velocity of both actors.

    `logic_factory()` returns one key-state-and-ramping object per actor (sentry_sim's DriveLogic): it
    needs press(char, now) -> 'quit' | 'camera' | None, target(now), step(now, dt) -> (vx, vy, wz),
    `keys`, `velocity` and `scale`. `team` 'blue' mirrors the target's I/J/K/L: the Sentry then looks
    down world -x.
    """

    def __init__(self, logic_factory, target_mode=MANUAL, paused=False, team='red'):
        self.target_mode = target_mode if target_mode in TARGET_MODES else MANUAL
        self.paused = bool(paused)
        self.mirror = -1.0 if str(team).lower() == 'blue' else 1.0
        self.logic = {actor: logic_factory() for actor in ACTORS}
        self.spin = SpinState()
        self.requests = []                  # for aim_target_driver.py: PARAM, RESET_TARGET, TAKE_OVER
        self.flush = 0                      # remaining zero target commands to send
        self.message = ''                   # one line of feedback for the status block

    # ---- keys ---------------------------------------------------------------------------------------
    def press(self, key, now):
        """Handle one key (a character, or an arrow by name). Returns 'quit', 'help', 'camera' or None."""
        if key in ARROW_KEYS:
            self.take_target()
            self.spin.press(key)
            return None
        if key in (ESC, '\x03'):
            return 'quit'
        if key == '\t':
            self.message = 'no TAB any more: W/A/S/D drive the Sentry and I/J/K/L the target, at once'
            return None
        if key == ' ':
            self.stop_all()
            self.message = 'both robots stopped'
            return None
        if key in ('+', '=', '-', '_'):
            for logic in self.logic.values():
                logic.press(key, now)
            return None
        lowered = key.lower()
        if lowered == 'f':
            return 'fire'
        if lowered in TARGET_KEYS:
            self.take_target()
            mapped = TARGET_KEYS[lowered]
            return self.logic[ACTOR_TARGET].press(mapped.upper() if key.isupper() else mapped, now)
        if lowered in SENTRY_KEYS or lowered == 'c':
            return self.logic[ACTOR_SENTRY].press(key, now)
        if lowered == 'p':
            self.set_paused(not self.paused)
            return None
        if lowered in MODE_KEYS:
            self.set_target_mode(MODE_KEYS[lowered])
            return None
        if lowered == 'r':
            self.reset_target()
            return None
        if lowered == 'h' or key == '?':
            return 'help'
        return None

    def take_target(self):
        """A target key while a trajectory or a pause owns the target: take it over where it is."""
        if self.target_mode == MANUAL and not self.paused:
            return
        self.requests.append((TAKE_OVER,))
        self.target_mode = MANUAL
        self.paused = False
        self.flush = 0
        self.message = 'target taken over where it is'

    def set_target_mode(self, mode):
        """Change what moves the target (from its base pose); the Sentry is never touched."""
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
        """Drop the held keys and the ramped velocity of one actor (and the target's spin)."""
        logic = self.logic[actor]
        logic.keys.clear()
        logic.velocity = [0.0, 0.0, 0.0]
        if actor == ACTOR_TARGET:
            self.spin.stop()

    def stop_all(self):
        for actor in ACTORS:
            self.stop(actor)

    # ---- output -------------------------------------------------------------------------------------
    def step(self, now, dt):
        """{actor: (vx, vy, wz)} to publish. The target's is in the world frame (mirrored for blue) and
        None when nothing may drive it manually, so the caller publishes nothing and the trajectory keeps
        the target to itself."""
        sentry = tuple(self.logic[ACTOR_SENTRY].step(now, dt))
        vx, vy, wz = self.logic[ACTOR_TARGET].step(now, dt)
        spin = self.spin.step(dt)
        if self.spin.active:
            wz = spin                       # the spin owns the target's yaw rate; U/O wait for it
        target = (self.mirror * vx, self.mirror * vy, wz)
        if self.target_mode != MANUAL or self.paused:
            if self.flush > 0:
                self.flush -= 1
                target = (0.0, 0.0, 0.0)
            elif self.paused and self.target_mode == MANUAL:
                target = (0.0, 0.0, 0.0)    # hold still, keep publishing zeros
            else:
                target = None
        return {ACTOR_SENTRY: sentry, ACTOR_TARGET: target}

    def take_requests(self):
        """The requests for aim_target_driver.py, oldest first."""
        requests, self.requests = self.requests, []
        return requests

    # ---- status -------------------------------------------------------------------------------------
    def status(self, gimbal_mode='', extra=''):
        """The status block, as a list of lines."""
        sentry = tuple(self.logic[ACTOR_SENTRY].velocity)
        vx, vy, wz = self.logic[ACTOR_TARGET].velocity
        if self.spin.active:
            wz = self.spin.rate
        scale = self.logic[ACTOR_SENTRY].scale
        lines = [
            'AUTOAIM SIM CONTROL',
            '',
            f'Target mode:   {self.target_mode.upper()}   (speed x{scale:.2f})',
            f'Target paused: {"YES" if self.paused else "NO"}',
            f'Target spin:   {self.spin.describe()}',
            f'Gimbal:        {gimbal_mode.upper() or "?"} (launch-time)',
            '',
            '          vx      vy      wz',
            '  Sentry  {:+.2f}   {:+.2f}   {:+.2f}   <- WASD QE'.format(*sentry),
            '  Target  {:+.2f}   {:+.2f}   {:+.2f}{}'.format(self.mirror * vx, self.mirror * vy, wz,
                                                             self.target_note()),
            '',
            'WASD Sentry | F fire | IJKL UO target | arrows spin | P pause | M 1-5 mode | H help | ESC exit',
        ]
        if extra:
            lines.append(extra)
        lines.append(self.message or '')
        return lines

    def target_note(self):
        """Why the target is or is not listening to the keys."""
        if self.target_mode != MANUAL:
            return f'   ({self.target_mode} drives it; IJKL takes it over)'
        if self.paused:
            return '   (paused; IJKL or P to resume)'
        return '   <- IJKL UO, arrows (world frame)'
