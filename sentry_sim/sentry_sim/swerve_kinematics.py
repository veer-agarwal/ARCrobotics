"""Swerve-drive kinematics for the four-module Sentry chassis.

Pure python: no ROS, no numpy. Shared by scripts/swerve_controller.py,
scripts/wheel_odometry.py and the offline tests.

Conventions (see CONTRACT.md):
    body frame: +X forward, +Y left, yaw positive counter-clockwise (about +Z)
    steer angle a: 0 = wheel rolling direction points +X, positive CCW about Z
    wheel angular velocity w: positive = the module moves along its steer
        direction at r * w (m/s); negative = rolls backwards
    module positions: fl=(+x,+y) fr=(+x,-y) rl=(-x,+y) rr=(-x,-y)

Inverse kinematics (module_targets): for module i at (px, py) the ground
velocity of the contact point is
        mx = vx - wz * py,   my = vy + wz * px
so the raw steer angle is atan2(my, mx) and the wheel speed |(mx, my)| / r.

Forward kinematics (forward_kinematics): the same two equations per module,
        vx - wz*py = r*w*cos(a)
        vy + wz*px = r*w*sin(a)
give 8 equations in the 3 unknowns (vx, vy, wz); solved in the least-squares
sense through the 3x3 normal equations.

Fixed-wheel drivetrains (v0.4: mecanum / xdrive, no steer joints) use the
drive-generic API wheel_dirs / fixed_wheel_targets / fixed_wheel_fk below.
"""
import math

MODULES = ['fl', 'fr', 'rl', 'rr']

_TWO_PI = 2.0 * math.pi


def module_positions(wheel_x, wheel_y):
    """Return {module: (px, py)} for modules at (+/-wheel_x, +/-wheel_y)."""
    wx, wy = float(wheel_x), float(wheel_y)
    return {'fl': (wx, wy), 'fr': (wx, -wy), 'rl': (-wx, wy), 'rr': (-wx, -wy)}


def wrap(a):
    """Wrap an angle to (-pi, pi]."""
    a = -((-a + math.pi) % _TWO_PI - math.pi)  # maps to (-pi, pi]
    if a <= -math.pi:  # guard for rounding on the boundary
        a += _TWO_PI
    return a


def module_targets(vx, vy, wz, pos, r):
    """Inverse kinematics.

    Args:
        vx, vy: body linear velocity (m/s); wz: yaw rate (rad/s)
        pos: {module: (px, py)} from module_positions()
        r: wheel radius (m)
    Returns:
        {module: (angle_rad, wheel_rad_s)} raw targets, before flip / unwrap.
        When a module's ground speed is (numerically) zero its angle is 0.0
        and its wheel speed 0.0; callers normally hold the previous steer
        angle in that case.
    """
    out = {}
    for m, (px, py) in pos.items():
        mx = vx - wz * py
        my = vy + wz * px
        speed = math.hypot(mx, my)
        if speed < 1e-12:
            out[m] = (0.0, 0.0)
        else:
            out[m] = (math.atan2(my, mx), speed / r)
    return out


def choose_steer(target_angle, current_angle, last_cmd):
    """Pick the steer command closest to where the module is, flipping the
    wheel direction if pointing the wheel the other way is shorter.

    Args:
        target_angle: raw steer angle from module_targets (rad)
        current_angle: measured steer joint angle (rad, may be multi-turn);
            None if unknown (no /joint_states yet)
        last_cmd: previously commanded (unwrapped) steer angle (rad)
    Returns:
        (unwrapped_cmd_angle, flip) where flip is +1 (wheel rolls forward
        along the steer direction) or -1 (module points 180 deg away, wheel
        rolls backwards). The command is unwrapped so it is continuous with
        the reference angle; it never asks a continuous joint to go the long
        way around.

    The reference the choice is made against is the measured angle when the
    module is close to tracking the last command, and the last command when
    it is still far away (mid re-steer). Referencing the last command in that
    case stops the flip decision from chattering while the module swings.
    """
    if current_angle is None:
        base = last_cmd
    elif abs(wrap(current_angle - last_cmd)) < 1.0:
        base = current_angle
    else:
        base = last_cmd
    d = wrap(target_angle - base)
    if abs(d) > math.pi / 2.0:
        d = wrap(d + math.pi)
        flip = -1
    else:
        flip = 1
    return base + d, flip


def steer_gain(err_abs, tol):
    """Wheel-speed scaling while a module is still re-steering.

    1.0 when |steer error| < tol, otherwise max(0, cos(err)) so the wheel is
    stopped when 90 deg or more off target and does not scrub sideways.
    """
    if err_abs < tol:
        return 1.0
    return max(0.0, math.cos(err_abs))


def _solve3(a, b):
    """Solve the 3x3 system a x = b by Cramer's rule. Returns None if singular."""
    (a00, a01, a02), (a10, a11, a12), (a20, a21, a22) = a
    det = (a00 * (a11 * a22 - a12 * a21)
           - a01 * (a10 * a22 - a12 * a20)
           + a02 * (a10 * a21 - a11 * a20))
    if abs(det) < 1e-12:
        return None

    def rep(col):
        m = [list(a[0]), list(a[1]), list(a[2])]
        for i in range(3):
            m[i][col] = b[i]
        (m00, m01, m02), (m10, m11, m12), (m20, m21, m22) = m
        return (m00 * (m11 * m22 - m12 * m21)
                - m01 * (m10 * m22 - m12 * m20)
                + m02 * (m10 * m21 - m11 * m20))

    return rep(0) / det, rep(1) / det, rep(2) / det


def forward_kinematics(steer, wheel_w, pos, r):
    """Least-squares body velocity (vx, vy, wz) from module steer angles and
    wheel angular velocities.

    Args:
        steer: {module: steer angle rad} (any wrap; only sin/cos are used)
        wheel_w: {module: wheel angular velocity rad/s} (sign = flip)
        pos: {module: (px, py)}
        r: wheel radius (m)
    Returns:
        (vx, vy, wz). Modules missing from steer or wheel_w are skipped; with
        fewer than two modules, or a singular system, or all-zero wheel
        speeds, returns (0.0, 0.0, 0.0).
    """
    # Normal equations A^T A x = A^T b, built row by row:
    #   row (1, 0, -py) . x = r w cos a
    #   row (0, 1,  px) . x = r w sin a
    n = 0
    s00 = s02 = s11 = s12 = s22 = 0.0
    t0 = t1 = t2 = 0.0
    any_speed = False
    for m, (px, py) in pos.items():
        if m not in steer or m not in wheel_w:
            continue
        a = steer[m]
        w = wheel_w[m]
        if abs(w) > 1e-9:
            any_speed = True
        b0 = r * w * math.cos(a)
        b1 = r * w * math.sin(a)
        s00 += 1.0
        s02 += -py
        s11 += 1.0
        s12 += px
        s22 += px * px + py * py
        t0 += b0
        t1 += b1
        t2 += -py * b0 + px * b1
        n += 1
    if n < 2 or not any_speed:
        return 0.0, 0.0, 0.0
    ata = ((s00, 0.0, s02), (0.0, s11, s12), (s02, s12, s22))
    sol = _solve3(ata, (t0, t1, t2))
    if sol is None:
        return 0.0, 0.0, 0.0
    return sol


# --------------------------------------------------------------------------- fixed-wheel drives
# (v0.4 addendum) mecanum and X-drive: no steer joints, 4 wheel joints only.
#
# Each wheel i gives ONE scalar equation in (vx, vy, wz):
#       r * w_i = a_i*vx + b_i*vy + c_i*wz
# Ground velocity of the contact point is  g_i = (vx - wz*py, vy + wz*px).
#   xdrive : the omni wheel rolls along d_i (CCW tangent) and its rollers are free
#            perpendicular to d_i, so  r*w_i = g_i . d_i
#            -> (a, b, c) = (dx, dy, -py*dx + px*dy)
#   mecanum: rolling direction (1, 0); the roller free direction f_i is fixed in
#            the body frame (fl,rr: (1,1)/sqrt2 ; fr,rl: (1,-1)/sqrt2). Projecting
#            g_i = r*w_i*(1,0) + s*f_i onto n_i (perpendicular to f_i) removes the
#            free roller motion; with lx = |px|, ly = |py| this gives exactly
#              w_fl = (vx - vy - (lx+ly)*wz)/r   w_fr = (vx + vy + (lx+ly)*wz)/r
#              w_rl = (vx + vy - (lx+ly)*wz)/r   w_rr = (vx - vy + (lx+ly)*wz)/r
FIXED_DRIVES = ('mecanum', 'xdrive')
DRIVES = ('swerve',) + FIXED_DRIVES

# mecanum row signs (a, b, sign of the (lx+ly) yaw term) per module
_MECANUM_ROWS = {'fl': (1.0, -1.0, -1.0), 'fr': (1.0, 1.0, 1.0),
                 'rl': (1.0, 1.0, -1.0), 'rr': (1.0, -1.0, 1.0)}
# mecanum roller free direction (zero-friction direction) in the body frame
MECANUM_ROLLER_FREE = {'fl': (1.0, 1.0), 'fr': (1.0, -1.0), 'rl': (1.0, -1.0), 'rr': (1.0, 1.0)}


def _check_fixed_drive(drive):
    if drive not in FIXED_DRIVES:
        raise ValueError("drive must be one of %s, got %r" % (FIXED_DRIVES, drive))


def wheel_dirs(drive, pos):
    """Unit rolling direction (dx, dy) of each wheel in the body frame.

    mecanum: (1, 0) for every wheel (axles along body Y).
    xdrive : CCW tangent at the wheel position, (-py, px)/|p| (axle points at the
             robot centre). A wheel at the origin gets (1, 0).
    """
    _check_fixed_drive(drive)
    out = {}
    for m, (px, py) in pos.items():
        if drive == 'mecanum':
            out[m] = (1.0, 0.0)
        else:
            n = math.hypot(px, py)
            out[m] = (-py / n, px / n) if n > 1e-12 else (1.0, 0.0)
    return out


def _fixed_rows(drive, pos):
    """{module: (a, b, c)} with r*w = a*vx + b*vy + c*wz for the given drive."""
    _check_fixed_drive(drive)
    rows = {}
    if drive == 'mecanum':
        for m, (px, py) in pos.items():
            a, b, s = _MECANUM_ROWS.get(m, (1.0, 0.0, 0.0))
            rows[m] = (a, b, s * (abs(px) + abs(py)))
    else:
        for m, (dx, dy) in wheel_dirs(drive, pos).items():
            px, py = pos[m]
            rows[m] = (dx, dy, -py * dx + px * dy)
    return rows


def fixed_wheel_targets(drive, vx, vy, wz, pos, r):
    """Inverse kinematics for mecanum / xdrive: {module: wheel angular velocity rad/s}."""
    rows = _fixed_rows(drive, pos)
    return {m: (a * vx + b * vy + c * wz) / r for m, (a, b, c) in rows.items()}


def fixed_wheel_fk(drive, wheel_w, pos, r):
    """Least-squares body velocity (vx, vy, wz) from the 4 wheel angular velocities
    of a mecanum / xdrive chassis (4 equations, 3 unknowns, normal equations).

    Modules missing from wheel_w are skipped; with fewer than 3 equations, an
    all-zero wheel set or a singular system returns (0.0, 0.0, 0.0).
    """
    rows = _fixed_rows(drive, pos)
    n = 0
    s00 = s01 = s02 = s11 = s12 = s22 = 0.0
    t0 = t1 = t2 = 0.0
    any_speed = False
    for m, (a, b, c) in rows.items():
        if m not in wheel_w:
            continue
        w = wheel_w[m]
        if abs(w) > 1e-9:
            any_speed = True
        rhs = r * w
        s00 += a * a
        s01 += a * b
        s02 += a * c
        s11 += b * b
        s12 += b * c
        s22 += c * c
        t0 += a * rhs
        t1 += b * rhs
        t2 += c * rhs
        n += 1
    if n < 3 or not any_speed:
        return 0.0, 0.0, 0.0
    ata = ((s00, s01, s02), (s01, s11, s12), (s02, s12, s22))
    sol = _solve3(ata, (t0, t1, t2))
    if sol is None:
        return 0.0, 0.0, 0.0
    return sol


def _selfcheck_fixed():
    import random
    r = 0.065
    pos = module_positions(0.18, 0.18)
    tol = 1e-9
    lx_ly = 0.36

    # mecanum pure forward: all wheels v/r
    w = fixed_wheel_targets('mecanum', 1.0, 0.0, 0.0, pos, r)
    for m in MODULES:
        assert abs(w[m] - 1.0 / r) < tol, ('mecanum forward', m, w[m])
    # mecanum pure strafe left: fl, rr = -v/r ; fr, rl = +v/r
    w = fixed_wheel_targets('mecanum', 0.0, 1.0, 0.0, pos, r)
    assert abs(w['fl'] + 1.0 / r) < tol and abs(w['rr'] + 1.0 / r) < tol, ('mecanum strafe', w)
    assert abs(w['fr'] - 1.0 / r) < tol and abs(w['rl'] - 1.0 / r) < tol, ('mecanum strafe', w)
    # mecanum pure yaw: signs (-, +, -, +) * (lx+ly)*wz/r
    wz = 2.0
    w = fixed_wheel_targets('mecanum', 0.0, 0.0, wz, pos, r)
    for m, s in zip(MODULES, (-1, 1, -1, 1)):
        assert abs(w[m] - s * lx_ly * wz / r) < tol, ('mecanum yaw', m, w[m])
    assert wheel_dirs('mecanum', pos) == {m: (1.0, 0.0) for m in MODULES}

    # xdrive directions: CCW tangent (-py, px)/|p|
    d = wheel_dirs('xdrive', pos)
    s2 = 1.0 / math.sqrt(2.0)
    want = {'fl': (-s2, s2), 'fr': (s2, s2), 'rl': (-s2, -s2), 'rr': (s2, -s2)}
    for m in MODULES:
        assert abs(d[m][0] - want[m][0]) < tol and abs(d[m][1] - want[m][1]) < tol, ('xdrive dir', m, d[m])
    # xdrive pure forward: w_i = vx*dx_i/r -> fl, rl negative; fr, rr positive; |w| = v/(sqrt2 r)
    w = fixed_wheel_targets('xdrive', 1.0, 0.0, 0.0, pos, r)
    for m, s in zip(MODULES, (-1, 1, -1, 1)):
        assert abs(w[m] - s * s2 / r) < tol, ('xdrive forward', m, w[m])
    # xdrive pure strafe left: w_i = vy*dy_i/r -> fl, fr positive; rl, rr negative
    w = fixed_wheel_targets('xdrive', 0.0, 1.0, 0.0, pos, r)
    for m, s in zip(MODULES, (1, 1, -1, -1)):
        assert abs(w[m] - s * s2 / r) < tol, ('xdrive strafe', m, w[m])
    # xdrive pure yaw (CCW): every wheel rolls forward along its tangent at wz*|p|/r
    w = fixed_wheel_targets('xdrive', 0.0, 0.0, wz, pos, r)
    for m in MODULES:
        assert abs(w[m] - wz * math.hypot(*pos[m]) / r) < tol, ('xdrive yaw', m, w[m])

    # FK(IK(v)) round trip for both drives on random v
    rng = random.Random(11)
    for drive in FIXED_DRIVES:
        for _ in range(50):
            v = (rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-6, 6))
            fk = fixed_wheel_fk(drive, fixed_wheel_targets(drive, *v, pos, r), pos, r)
            for a, b in zip(fk, v):
                assert abs(a - b) < tol, ('fixed roundtrip', drive, v, fk)
        assert fixed_wheel_fk(drive, {m: 0.0 for m in MODULES}, pos, r) == (0.0, 0.0, 0.0)
        assert fixed_wheel_fk(drive, {}, pos, r) == (0.0, 0.0, 0.0)
    try:
        fixed_wheel_targets('swerve', 1.0, 0.0, 0.0, pos, r)
        raise AssertionError('swerve accepted by fixed_wheel_targets')
    except ValueError:
        pass


def _selfcheck():
    r = 0.065
    pos = module_positions(0.18, 0.18)
    tol = 1e-9

    # pure forward: all angles 0, speeds v/r
    t = module_targets(1.0, 0.0, 0.0, pos, r)
    for m in MODULES:
        assert abs(t[m][0]) < tol, ('forward angle', m, t[m])
        assert abs(t[m][1] - 1.0 / r) < tol, ('forward speed', m, t[m])

    # pure yaw: tangential angles (perpendicular to the radius vector)
    t = module_targets(0.0, 0.0, 2.0, pos, r)
    for m in MODULES:
        px, py = pos[m]
        radial = math.atan2(py, px)
        assert abs(wrap(t[m][0] - radial - math.pi / 2)) < tol, ('yaw angle', m)
        assert abs(t[m][1] - 2.0 * math.hypot(px, py) / r) < tol, ('yaw speed', m)

    # FK(IK(v)) round-trip, including through flipped modules
    for v in [(1.0, 0.0, 0.0), (0.0, -1.5, 0.0), (0.0, 0.0, 3.0),
              (2.0, 2.0, 3.0), (-0.7, 0.3, -1.2), (3.0, -1.0, 6.0)]:
        t = module_targets(*v, pos, r)
        steer, ww = {}, {}
        for i, m in enumerate(MODULES):
            ang, w = t[m]
            if i % 2:  # flip alternate modules to exercise the sign handling
                ang, w = wrap(ang + math.pi), -w
            steer[m], ww[m] = ang, w
        fk = forward_kinematics(steer, ww, pos, r)
        for a, b in zip(fk, v):
            assert abs(a - b) < tol, ('roundtrip', v, fk)

    # zero / degenerate
    assert forward_kinematics({m: 0.0 for m in MODULES}, {m: 0.0 for m in MODULES}, pos, r) == (0.0, 0.0, 0.0)
    assert forward_kinematics({}, {}, pos, r) == (0.0, 0.0, 0.0)

    # choose_steer: flips when target is > 90 deg away, otherwise not
    cmd, flip = choose_steer(math.radians(170), 0.0, 0.0)
    assert flip == -1 and abs(cmd - math.radians(-10)) < tol, (cmd, flip)
    cmd, flip = choose_steer(math.radians(80), 0.0, 0.0)
    assert flip == 1 and abs(cmd - math.radians(80)) < tol, (cmd, flip)
    # unwrapping: current at 3 turns + small, target near -pi -> command stays near current
    cur = 6 * math.pi + 0.1
    cmd, flip = choose_steer(math.pi - 0.05, cur, cur)
    assert flip == -1 and abs(cmd - (cur - 0.15)) < tol, (cmd, flip)
    # unknown current angle falls back to last command
    cmd, flip = choose_steer(0.5, None, 0.4)
    assert flip == 1 and abs(cmd - 0.5) < tol

    # wrap and steer_gain
    assert abs(wrap(3 * math.pi) - math.pi) < tol
    assert abs(wrap(-math.pi) - math.pi) < tol
    assert abs(wrap(0.3) - 0.3) < tol
    assert steer_gain(0.1, 0.35) == 1.0
    assert abs(steer_gain(math.pi / 3, 0.35) - 0.5) < tol
    assert steer_gain(math.pi / 2 + 0.1, 0.35) == 0.0

    _selfcheck_fixed()
    print('PASS')


if __name__ == '__main__':
    _selfcheck()
