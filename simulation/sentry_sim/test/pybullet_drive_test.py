#!/usr/bin/env python3
"""Physics regression test of the Sentry URDF in PyBullet (no Gazebo / ROS needed).

    pip install pybullet xacro
    python3 test/pybullet_drive_test.py [--verbose] [--gui] [--drive swerve|xdrive|mecanum|all]

PyBullet is NOT DART: contact stiffness, friction pyramids and motor models differ from
Gazebo Harmonic, so the numbers here are a sanity guard on the URDF (masses, CoM, wheel
placement, joint limits), on the shared swerve kinematics and on the controller's ramp
limits, not a prediction of exact Gazebo behaviour. The drive loop imports the real
sentry_sim.swerve_kinematics (module_targets / choose_steer / steer_gain) and mirrors the
speed and acceleration ramp of scripts/swerve_controller.py at 100 Hz; only the motor
commands are re-implemented with PyBullet motors:
    steer  = POSITION_CONTROL, force 2.0 N*m, max 12 rad/s   (GM6020)
    wheel  = VELOCITY_CONTROL, force 4.0 N*m, max 50 rad/s   (M3508 19:1)
    pitch  = POSITION_CONTROL, force 3.0 N*m                 (pitch motor, gravity loaded)

Every scenario has numeric assertions and prints PASS/FAIL; exit status 1 on any failure.
The arena pieces (ramps, rails, bumpy road, wall, 30 deg slope) are built in-script from the
same numbers as worlds/make_arena.py; ground and boxes use mu = 1.0.

Drivetrains (--drive, default all; the URDF is rendered with the xacro arg drive:=<drive>):
    swerve   full scenario list above
    xdrive   fixed omni wheels. PyBullet has no roller model, so each wheel link gets anisotropic
             friction in its link frame: anisotropicFriction=[1, 0.05, 1] (local Y = axle = roller
             free direction, local X/Z = rolling grip). Because the axle IS the wheel's spin axis the
             free direction stays fixed while the wheel turns, so this is physically faithful. A probe
             scenario (motors released, kick along +X, robot must coast) confirms the axis convention
             before the drive scenarios (settle, forward, strafe, yaw, 15 deg ramp, wall). Wheel
             speeds come from fixed_wheel_targets with the same ramp; no steer scenario.
    mecanum  the roller free direction is fixed in the BODY frame but PyBullet's per-link anisotropic
             friction rotates with the wheel, so mecanum cannot be simulated here: only the URDF load,
             mass/CoM and static settle run; the drive scenarios are SKIPPED (kinematics are covered by
             the unit tests in sentry_sim/swerve_kinematics.py and test/check_model.py).
"""
import argparse
import math
import os
import sys
import tempfile
import time

import pybullet as p

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sentry_sim.swerve_kinematics import (MODULES, FIXED_DRIVES, choose_steer, module_positions,  # noqa: E402
                                          module_targets, steer_gain, wrap, fixed_wheel_targets)

# ---------------------------------------------------------------- CONTRACT numbers
WHEEL_X, WHEEL_Y, R = 0.18, 0.18, 0.065
MAX_SPEED, MAX_YAW = 3.0, 6.0
MAX_ACCEL, MAX_YAW_ACCEL = 4.0, 12.0
STEER_TORQUE, STEER_MAX_RATE = 2.0, 12.0
WHEEL_TORQUE, WHEEL_MAX_RATE, WHEEL_DEADBAND = 4.0, 50.0, 0.3
STEER_TOL = 0.35
PITCH_EFFORT = 3.0
PITCH_LOWER, PITCH_UPPER = -0.4363, 0.4887
CTRL_RATE = 100.0
WHEEL_CONTACT_K, WHEEL_CONTACT_D = 5.0e4, 1.0e3   # N/m, N*s/m spring-damper tyre contact (PyBullet only)
DT = 1.0 / 1000.0                 # physics step
CTRL_EVERY = int(round(1.0 / (CTRL_RATE * DT)))

VERBOSE = False
GUI = False
RESULTS = []
CURRENT_DRIVE = 'swerve'
XDRIVE_ROLLER_MU = 0.05       # friction scale along the omni wheel axle (roller free direction)


def deg(x):
    return math.degrees(x)


def vlog(msg):
    if VERBOSE:
        print('       ' + msg)


def report(name, ok, detail):
    RESULTS.append((CURRENT_DRIVE, name, bool(ok), detail))
    print(f'[{"PASS" if ok else "FAIL"}] {CURRENT_DRIVE:8s}{name:34s} {detail}')


def skip(name, detail):
    print(f'[SKIP] {CURRENT_DRIVE:8s}{name:34s} {detail}')


# ---------------------------------------------------------------- URDF
def render_urdf(drive='swerve'):
    import xacro
    src = open(os.path.join(PKG, 'urdf', 'sentry.urdf.xacro')).read().replace('$(find sentry_sim)', PKG)
    d = tempfile.mkdtemp(prefix=f'sentry_pb_{drive}_')
    xp = os.path.join(d, 'sentry.urdf.xacro')
    open(xp, 'w').write(src)
    up = os.path.join(d, 'sentry.urdf')
    mappings = {} if drive == 'swerve' else {'drive': drive}
    open(up, 'w').write(xacro.process_file(xp, mappings=mappings).toprettyxml(indent='  '))
    return up


def urdf_has_drive(urdf_path, drive):
    """True when the rendered URDF really is the requested drivetrain (xacro ignores unknown args)."""
    import xml.etree.ElementTree as ET
    joints = {j.get('name') for j in ET.parse(urdf_path).getroot().findall('joint')}
    has_steer = any(j.endswith('_steer_joint') for j in joints)
    return has_steer if drive == 'swerve' else not has_steer


# ---------------------------------------------------------------- world
def add_box(pos, size, rpy=(0, 0, 0), mu=1.0):
    c = p.createCollisionShape(p.GEOM_BOX, halfExtents=[s / 2 for s in size])
    b = p.createMultiBody(0, c, basePosition=pos, baseOrientation=p.getQuaternionFromEuler(rpy))
    p.changeDynamics(b, -1, lateralFriction=mu)
    return b


def add_rod(pos, radius, length):
    c = p.createCollisionShape(p.GEOM_CYLINDER, radius=radius, height=length)
    b = p.createMultiBody(0, c, basePosition=pos, baseOrientation=p.getQuaternionFromEuler((math.pi / 2, 0, 0)))
    p.changeDynamics(b, -1, lateralFriction=1.0)
    return b


def add_ramp(x0, y, h, deg_, lane_w, plat_len, t=0.05):
    """Ramp starting at x0 rising in +x to a platform of height h. Returns (plat_x0, plat_x1)."""
    th = math.radians(deg_)
    d = h / math.tan(th)
    L = h / math.sin(th)
    add_box((x0 + d / 2 + (t / 2) * math.sin(th), y, h / 2 - (t / 2) * math.cos(th)), (L, lane_w, t), (0, -th, 0))
    add_box((x0 + d + plat_len / 2, y, h / 2), (plat_len, lane_w, h))
    return x0 + d, x0 + d + plat_len


class Arena:
    def __init__(self):
        plane = p.createCollisionShape(p.GEOM_PLANE)
        ground = p.createMultiBody(0, plane)
        p.changeDynamics(ground, -1, lateralFriction=1.0)
        # 15 deg ramp to a 0.2 m platform (arc_arena high ground), lane y = 4
        self.p15 = add_ramp(3.0, 4.0, 0.2, 15, 1.5, 2.0)
        # rails on the platform, 0.15 m tall (inner faces 0.60 m from the lane centre)
        self.rail_half = 0.62
        for s in (+1, -1):
            add_box(((self.p15[0] + self.p15[1]) / 2, 4.0 + s * self.rail_half, 0.2 + 0.075), (2.0, 0.04, 0.15))
        # 20 deg ramp to 0.25 m, lane y = -4
        self.p20 = add_ramp(3.0, -4.0, 0.25, 20, 2.0, 2.5)
        # wall at x = -3 (face at -2.95), lane y = 0
        self.wall_face = -3.0 + 0.05
        add_box((-3.0, 0, 0.5), (0.1, 6.0, 1.0))
        # bumpy road: rods r 0.015 every 0.12 m across lane y = -8
        self.rod_x = [2.0 + k * 0.12 for k in range(6)]
        for x in self.rod_x:
            add_rod((x, -8.0, 0.0), 0.015, 2.0)
        # 30 deg static slope, lane y = 8: box top surface rising with +x
        self.slope_deg = 30.0
        th = math.radians(self.slope_deg)
        self.slope_c = (0.0, 8.0, 1.0)
        self.slope_t = 0.1
        add_box(self.slope_c, (3.0, 2.0, self.slope_t), (0, -th, 0))
        self.slope_n = (-math.sin(th), 0.0, math.cos(th))

    def slope_pose(self, clearance=0.01):
        """Base pose that puts the robot flat on the 30 deg slope, at the slope centre."""
        n = self.slope_n
        pos = [c + (self.slope_t / 2 + clearance) * ni for c, ni in zip(self.slope_c, n)]
        return pos, p.getQuaternionFromEuler((0, -math.radians(self.slope_deg), 0))


# ---------------------------------------------------------------- robot + controller
class Robot:
    def __init__(self, urdf, drive='swerve'):
        self.drive = drive
        self.fixed = drive in FIXED_DRIVES
        self.id = p.loadURDF(urdf, [0, 0, 0.02], useFixedBase=False)
        nj = p.getNumJoints(self.id)
        self.jid = {p.getJointInfo(self.id, j)[1].decode(): j for j in range(nj)}
        for j in range(nj):
            p.setJointMotorControl2(self.id, j, p.VELOCITY_CONTROL, force=0)  # release default motors
        for m in MODULES:
            # mu 1.0 tyre. Bullet's rigid cylinder-on-plane contact chatters (normal force flickers on/off
            # every few ms and the wheel loses traction); a stiff spring contact (~1 mm sag under 50 N) gives
            # a steady contact patch, which is what DART's contact solver produces in Gazebo.
            p.changeDynamics(self.id, self.jid[f'{m}_wheel_joint'], lateralFriction=1.0,
                             contactStiffness=WHEEL_CONTACT_K, contactDamping=WHEEL_CONTACT_D)
            if drive == 'xdrive':
                # omni wheel: rollers free along the axle (= wheel link local Y, the spin axis, so this
                # direction does not rotate with the wheel), full grip along the rolling direction.
                p.changeDynamics(self.id, self.jid[f'{m}_wheel_joint'],
                                 anisotropicFriction=[1.0, XDRIVE_ROLLER_MU, 1.0])
        self.mass = sum(p.getDynamicsInfo(self.id, l)[0] for l in range(-1, nj))
        com = [0.0, 0.0, 0.0]
        for l in range(-1, nj):
            mass = p.getDynamicsInfo(self.id, l)[0]
            pos = p.getBasePositionAndOrientation(self.id)[0] if l == -1 else p.getLinkState(self.id, l)[0]
            com = [c + mass * x for c, x in zip(com, pos)]
        self.com_z = com[2] / self.mass
        self.pos = module_positions(WHEEL_X, WHEEL_Y)
        self.pitch_target = 0.0
        self.reset()

    # controller state, mirrors swerve_controller.py
    def reset(self, xyz=(0, 0, 0.02), quat=(0, 0, 0, 1)):
        p.resetBasePositionAndOrientation(self.id, list(xyz), list(quat))
        p.resetBaseVelocity(self.id, [0, 0, 0], [0, 0, 0])
        for j in self.jid.values():
            p.resetJointState(self.id, j, 0, 0)
        self.cur = [0.0, 0.0, 0.0]
        self.steer_cmd = {m: 0.0 for m in MODULES}
        self.flip = {m: 1 for m in MODULES}
        self.wheel_cmd = {m: 0.0 for m in MODULES}
        self.pitch_target = 0.0
        self.brake = False
        self.release = False   # True: wheel motors torque-free (free-rolling probe)
        # give the wheels a tiny settle so the first contact is clean
        self.command_motors()

    def steer_angle(self, m):
        if self.fixed:
            return 0.0
        return p.getJointState(self.id, self.jid[f'{m}_steer_joint'])[0]

    def wheel_rate(self, m):
        return p.getJointState(self.id, self.jid[f'{m}_wheel_joint'])[1]

    def pitch_angle(self):
        return p.getJointState(self.id, self.jid['pitch_joint'])[0]

    def base(self):
        (x, y, z), q = p.getBasePositionAndOrientation(self.id)
        r, pt, yw = p.getEulerFromQuaternion(q)
        return (x, y, z), (r, pt, yw)

    def speed(self):
        v, w = p.getBaseVelocity(self.id)
        return v, w

    def control(self, target, dt):
        """One 100 Hz controller tick: ramp + IK + steer selection, exactly like swerve_controller.py."""
        for k, lim in ((0, MAX_ACCEL), (1, MAX_ACCEL), (2, MAX_YAW_ACCEL)):
            step = lim * dt
            self.cur[k] += max(-step, min(step, target[k] - self.cur[k]))
        vx, vy, wz = self.cur
        v = math.hypot(vx, vy)
        if v > MAX_SPEED:
            vx, vy = vx * MAX_SPEED / v, vy * MAX_SPEED / v
        wz = max(-MAX_YAW, min(MAX_YAW, wz))
        if self.fixed:
            ww = fixed_wheel_targets(self.drive, vx, vy, wz, self.pos, R)
            for m in MODULES:
                w = ww[m]
                if abs(w) < WHEEL_DEADBAND:
                    w = 0.0
                self.wheel_cmd[m] = max(-WHEEL_MAX_RATE, min(WHEEL_MAX_RATE, w))
            self.command_motors()
            return
        raw = module_targets(vx, vy, wz, self.pos, R)
        for m in MODULES:
            ang, wheel_w = raw[m]
            if wheel_w * R >= 1e-3:
                self.steer_cmd[m], self.flip[m] = choose_steer(ang, self.steer_angle(m), self.steer_cmd[m])
            err = abs(wrap(self.steer_cmd[m] - self.steer_angle(m)))
            w = self.flip[m] * wheel_w * steer_gain(err, STEER_TOL)
            if abs(w) < WHEEL_DEADBAND:
                w = 0.0
            self.wheel_cmd[m] = max(-WHEEL_MAX_RATE, min(WHEEL_MAX_RATE, w))
        self.command_motors()

    def command_motors(self):
        for m in MODULES:
            if not self.fixed:
                p.setJointMotorControl2(self.id, self.jid[f'{m}_steer_joint'], p.POSITION_CONTROL,
                                        targetPosition=self.steer_cmd[m], force=STEER_TORQUE,
                                        maxVelocity=STEER_MAX_RATE)
            p.setJointMotorControl2(self.id, self.jid[f'{m}_wheel_joint'], p.VELOCITY_CONTROL,
                                    targetVelocity=0.0 if self.brake else self.wheel_cmd[m],
                                    force=0.0 if self.release else WHEEL_TORQUE)
        p.setJointMotorControl2(self.id, self.jid['pitch_joint'], p.POSITION_CONTROL,
                                targetPosition=self.pitch_target, force=PITCH_EFFORT)


class Sim:
    def __init__(self, urdf, drive='swerve'):
        p.connect(p.GUI if GUI else p.DIRECT)
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(DT)
        self.arena = Arena()
        self.robot = Robot(urdf, drive)
        self.t = 0.0

    def close(self):
        try:
            p.disconnect()
        except Exception:  # noqa: BLE001
            pass

    def run(self, target, secs, label, on_step=None):
        """Drive with a body twist target for secs. Returns a dict of what happened."""
        rb = self.robot
        (x0, y0, z0), (_, _, yaw0) = rb.base()
        worst_tilt, worst_roll, worst_pitch = 0.0, 0.0, 0.0
        heading = 0.0
        prev_yaw = yaw0
        zmin, zmax = z0, z0
        n = int(round(secs / DT))
        for i in range(n):
            if i % CTRL_EVERY == 0:
                rb.control(target, CTRL_EVERY * DT)
            p.stepSimulation()
            self.t += DT
            (x, y, z), (r, pt, yw) = rb.base()
            worst_roll = max(worst_roll, abs(r))
            worst_pitch = max(worst_pitch, abs(pt))
            worst_tilt = max(worst_roll, worst_pitch)
            heading += wrap(yw - prev_yaw)
            prev_yaw = yw
            zmin, zmax = min(zmin, z), max(zmax, z)
            if on_step is not None:
                on_step(i * DT, (x, y, z), (r, pt, yw))
            if GUI:
                time.sleep(DT)
        (x, y, z), (r, pt, yw) = rb.base()
        v, w = rb.speed()
        out = dict(x=x, y=y, z=z, dx=x - x0, dy=y - y0, dz=z - z0, roll=r, pitch=pt, yaw=yw,
                   heading=heading, tilt=worst_tilt, worst_roll=worst_roll, worst_pitch=worst_pitch,
                   v=v, w=w, zmin=zmin, zmax=zmax)
        vlog(f'{label:28s} pos=({x:6.2f},{y:6.2f},{z:5.3f}) yaw={deg(yw):7.1f} heading={deg(heading):7.1f} '
             f'v=({v[0]:5.2f},{v[1]:5.2f}) max|roll/pitch|={deg(worst_tilt):5.1f} deg')
        return out


def fmt(o, *keys):
    parts = []
    for k in keys:
        val = o[k]
        if k in ('tilt', 'roll', 'pitch', 'yaw', 'heading', 'worst_roll', 'worst_pitch'):
            parts.append(f'{k}={deg(val):.1f}deg')
        elif k == 'v':
            parts.append(f'v=({val[0]:.2f},{val[1]:.2f})')
        else:
            parts.append(f'{k}={val:.3f}')
    return ' '.join(parts)


# ---------------------------------------------------------------- scenarios
def scenario_settle(sim):
    o = sim.run((0, 0, 0), 1.0, 'settle')
    sp = math.hypot(*o['v'][:2])
    ok = sp < 1e-2 and abs(o['v'][2]) < 1e-2 and o['tilt'] < math.radians(1) and 0.0 <= o['z'] < 0.03
    report('settle 1 s', ok, f'|v|={sp:.4f} z={o["z"]:.3f} {fmt(o, "tilt")}')


def scenario_forward(sim):
    o = sim.run((1.0, 0, 0), 2.0, 'forward 1 m/s')
    ok = 1.6 <= o['dx'] <= 2.0 and abs(o['yaw']) < math.radians(5) and o['tilt'] < math.radians(2) and abs(o['dy']) < 0.1
    report('forward 1 m/s 2 s', ok, fmt(o, 'dx', 'dy', 'yaw', 'tilt'))
    sim.run((0, 0, 0), 1.0, 'stop')


def scenario_strafe(sim):
    o = sim.run((0, 1.0, 0), 2.0, 'strafe left 1 m/s')
    ok = 1.4 <= o['dy'] <= 2.0 and abs(o['dx']) < 0.3 and abs(o['yaw']) < math.radians(8) and o['tilt'] < math.radians(2)
    report('strafe 1 m/s 2 s', ok, fmt(o, 'dy', 'dx', 'yaw', 'tilt'))
    sim.run((0, 0, 0), 1.0, 'stop')


def scenario_yaw(sim):
    # ramp 2/12 s, then 2 rad/s: expect ~ (3 - 0.083) * 2 rad = 334 deg
    o = sim.run((0, 0, 2.0), 3.0, 'yaw 2 rad/s')
    drift = math.hypot(o['dx'], o['dy'])
    ok = deg(o['heading']) > 250 and drift < 0.3 and o['tilt'] < math.radians(3)
    report('yaw 2 rad/s 3 s', ok, f'{fmt(o, "heading", "tilt")} drift={drift:.3f}')
    sim.run((0, 0, 0), 1.0, 'stop')


def scenario_fast(sim):
    sim.robot.reset()
    o1 = sim.run((2.5, 0, 0), 3.0, 'fast fwd 2.5 m/s')
    o2 = sim.run((-2.5, 0, 0), 2.0, 'hard reverse')
    ok = (o1['v'][0] > 2.2 and o1['tilt'] < math.radians(3) and abs(o1['yaw']) < math.radians(5)
          and o2['v'][0] < -2.0 and o2['tilt'] < math.radians(3))
    report('fast fwd 2.5 + hard reverse', ok, f'fwd {fmt(o1, "dx", "v", "tilt")} | rev {fmt(o2, "v", "tilt")}')
    sim.run((0, 0, 0), 1.0, 'stop')


def scenario_steer_response(sim):
    sim.robot.reset()
    sim.run((0, 0, 0), 0.5, 'rest')
    reached = {}

    def on_step(t, pos, rpy):
        if t <= 0.35 + 1e-9:
            for m in MODULES:
                a = abs(wrap(sim.robot.steer_angle(m)))
                if abs(a - math.pi / 2) < math.radians(5) and m not in reached:
                    reached[m] = t
    sim.run((0, 1.0, 0), 1.0, 'strafe from rest', on_step)
    ok = all(m in reached for m in MODULES)
    detail = ' '.join(f'{m}:{reached[m]:.3f}s' if m in reached else f'{m}:--' for m in MODULES)
    report('steer 0->90 deg within 0.35 s', ok, detail + f'  (now {" ".join(f"{deg(wrap(sim.robot.steer_angle(m))):.0f}" for m in MODULES)} deg)')
    sim.run((0, 0, 0), 1.0, 'stop')


def scenario_ramp15(sim):
    sim.robot.reset((1.0, 4.0, 0.02))
    o = sim.run((1.0, 0, 0), 4.0, 'up 15deg ramp')
    on_plat = sim.arena.p15[0] + 0.35 < o['x'] < sim.arena.p15[1] - 0.35
    ok = 0.19 <= o['z'] <= 0.21 and o['tilt'] <= math.radians(16.5) and on_plat and abs(o['pitch']) < math.radians(2)
    report('15 deg ramp up', ok, f'{fmt(o, "x", "z", "tilt", "pitch")} platform x {sim.arena.p15[0]:.2f}..{sim.arena.p15[1]:.2f}')


def scenario_rail(sim):
    px = (sim.arena.p15[0] + sim.arena.p15[1]) / 2
    sim.robot.reset((px, 4.0, 0.22))
    sim.run((0, 0, 0), 0.5, 'settle on platform')
    o = sim.run((0, 1.0, 0), 2.0, 'strafe into rail')
    ok = 0.15 < o['dy'] < 0.35 and o['tilt'] < math.radians(3) and 0.19 <= o['z'] <= 0.22
    report('strafe into 0.15 m rail (blocked)', ok, fmt(o, 'dy', 'z', 'tilt'))
    sim.run((0, 0, 0), 1.0, 'stop')


def scenario_ramp20(sim):
    sim.robot.reset((1.5, -4.0, 0.02))
    o1 = sim.run((1.0, 0, 0), 4.0, 'up 20deg ramp')
    on_plat = sim.arena.p20[0] + 0.35 < o1['x'] < sim.arena.p20[1] - 0.35
    ok1 = 0.24 <= o1['z'] <= 0.26 and o1['tilt'] <= math.radians(21.5) and on_plat
    sim.run((0, 0, 0), 1.0, 'stop on high ground')
    o2 = sim.run((-1.0, 0, 0), 4.0, 'back down 20deg ramp')
    o3 = sim.run((0, 0, 0), 1.0, 'stop')
    # descending at 1 m/s the nose dips a few degrees past the ramp angle at the lip; allow ramp + 5 deg
    ok2 = o3['z'] < 0.03 and o2['tilt'] <= math.radians(25.0) and o3['x'] < sim.arena.p20[0] - 0.7 and o3['tilt'] < math.radians(3)
    report('20 deg ramp up', ok1, f'{fmt(o1, "x", "z", "tilt")} platform x {sim.arena.p20[0]:.2f}..{sim.arena.p20[1]:.2f}')
    report('20 deg ramp back down', ok2, fmt(o3, 'x', 'z') + ' ' + fmt(o2, 'tilt'))


def scenario_slope30(sim):
    pos, quat = sim.arena.slope_pose()
    sim.robot.reset(pos, quat)
    sim.robot.brake = True
    x0, y0, z0 = pos
    o = sim.run((0, 0, 0), 3.0, '30 deg slope, brakes')
    slide = math.hypot(o['x'] - x0, o['y'] - y0)
    ok = (o['tilt'] < math.radians(32) and abs(o['roll']) < math.radians(32)
          and math.radians(27) < abs(o['pitch']) < math.radians(32)
          and o['z'] >= z0 - 0.05 and slide < 0.3)
    report('30 deg static incline (brakes)', ok, f'{fmt(o, "pitch", "roll", "tilt")} z={o["z"]:.3f} (expected {z0:.3f}) slide={slide:.3f}')
    sim.robot.brake = False


def scenario_bumpy(sim):
    last = sim.arena.rod_x[-1]
    sim.robot.reset((0.5, -8.0, 0.02))
    o1 = sim.run((1.0, 0, 0), 3.0, 'bumpy road 1 m/s')
    ok1 = o1['dx'] > 0.6 and o1['x'] > last and o1['tilt'] < math.radians(8) and abs(o1['yaw']) < math.radians(15)
    report('bumpy road 1 m/s', ok1, f'{fmt(o1, "dx", "x", "tilt", "yaw")} last rod x={last:.2f}')
    sim.robot.reset((0.5, -8.0, 0.02))
    o2 = sim.run((2.5, 0, 0), 2.0, 'bumpy road 2.5 m/s')
    flipped = o2['worst_roll'] > math.radians(60) or o2['worst_pitch'] > math.radians(60) or o2['z'] > 0.3
    ok2 = o2['x'] > last + 0.3 and o2['tilt'] < math.radians(25) and not flipped
    report('bumpy road 2.5 m/s', ok2, f'{fmt(o2, "dx", "x", "tilt", "yaw")} flipped={flipped}')
    sim.run((0, 0, 0), 1.0, 'stop')


def scenario_wall(sim):
    sim.robot.reset((-1.5, 0.0, 0.02))
    half_len = 0.58 / 2  # armor envelope
    contact_x = sim.arena.wall_face + half_len
    o = sim.run((-1.5, 0, 0), 3.0, 'into wall at 1.5 m/s')
    ok = abs(o['x'] - contact_x) < 0.05 and o['tilt'] < math.radians(3) and abs(o['yaw']) < math.radians(5)
    report('wall at 1.5 m/s (stops)', ok, f'x={o["x"]:.3f} contact={contact_x:.3f} {fmt(o, "tilt", "yaw")}')
    sim.run((0, 0, 0), 1.0, 'stop')


def scenario_pitch(sim):
    sim.robot.reset()
    sim.run((0, 0, 0), 0.5, 'rest')
    worst_over = 0.0
    errs = {}

    def on_step(t, pos, rpy):
        nonlocal worst_over
        a = sim.robot.pitch_angle()
        worst_over = max(worst_over, PITCH_LOWER - a, a - PITCH_UPPER)
    for tgt in (PITCH_LOWER, PITCH_UPPER, 0.0):
        sim.robot.pitch_target = tgt
        sim.run((0, 0, 0), 1.5, f'pitch -> {tgt:+.3f}', on_step)
        errs[tgt] = sim.robot.pitch_angle() - tgt
    ok = all(abs(e) < math.radians(1) for e in errs.values()) and worst_over < math.radians(1)
    report('pitch hold -25/+28/0 deg', ok,
           ' '.join(f'{deg(t):+.0f}deg:err={deg(e):+.2f}' for t, e in errs.items()) + f' overshoot={deg(worst_over):.2f}deg')
    sim.robot.pitch_target = 0.0


def scenario_slip(sim):
    sim.robot.reset()
    sim.run((0, 0, 0), 0.5, 'rest')
    ratios = []

    def on_step(t, pos, rpy):
        v, _ = sim.robot.speed()
        body = math.hypot(v[0], v[1])
        wheel = sum(abs(sim.robot.wheel_rate(m)) for m in MODULES) / 4 * R
        if wheel > 0.2:
            ratios.append(max(0.0, (wheel - body) / wheel))
    o = sim.run((MAX_SPEED, 0, 0), MAX_SPEED / MAX_ACCEL, 'max accel from rest', on_step)
    avg = sum(ratios) / len(ratios) if ratios else 1.0
    ok = ratios and avg < 0.25 and o['v'][0] > 0.8 * MAX_SPEED
    report('wheel slip during max accel', ok, f'avg slip ratio={avg:.3f} over {len(ratios)} samples, v={o["v"][0]:.2f}')
    sim.run((0, 0, 0), 1.5, 'stop')


def scenario_xdrive_friction_probe(sim):
    """Empirical check of PyBullet's anisotropicFriction axis convention for the omni wheels.

    Motors released (torque free) and the body kicked to 1 m/s along +X. With the axle (link Y) as
    the low-friction direction every wheel either rolls (grip direction, no resistance when free)
    or slides on its rollers (mu 0.05), so the robot coasts ~0.75 m in 1 s. If the convention were
    the other way round (free along the rolling direction, grip along the axle) the axle components
    would see mu 1.0 and the robot would stop within ~0.1 m.
    """
    rb = sim.robot
    rb.reset()
    sim.run((0, 0, 0), 0.5, 'rest')
    rb.release = True
    rb.command_motors()
    (x0, y0, _), _ = rb.base()
    p.resetBaseVelocity(rb.id, [1.0, 0.0, 0.0], [0, 0, 0])
    o = sim.run((0, 0, 0), 1.0, 'coast +X, motors free')
    rb.release = False
    rb.command_motors()
    # braked wheels for contrast: the same kick must now be stopped by rolling-direction grip
    rb.reset()
    sim.run((0, 0, 0), 0.5, 'rest')
    rb.brake = True
    (xb, yb, _), _ = rb.base()
    p.resetBaseVelocity(rb.id, [1.0, 0.0, 0.0], [0, 0, 0])
    ob = sim.run((0, 0, 0), 1.0, 'kick +X, brakes')
    rb.brake = False
    coast = o['x'] - x0
    braked = ob['x'] - xb
    ok = coast > 0.5 and abs(o['dy']) < 0.15 and braked < 0.5 * coast
    report('omni roller axis convention', ok,
           f'free-rolling coast={coast:.3f} m (expect >0.5), braked={braked:.3f} m, dy={o["dy"]:.3f}')
    sim.run((0, 0, 0), 0.5, 'stop')


SCENARIOS = {
    'swerve': [scenario_settle, scenario_forward, scenario_strafe, scenario_yaw, scenario_fast,
               scenario_steer_response, scenario_ramp15, scenario_rail, scenario_ramp20, scenario_slope30,
               scenario_bumpy, scenario_wall, scenario_pitch, scenario_slip],
    'xdrive': [scenario_settle, scenario_xdrive_friction_probe, scenario_forward, scenario_strafe,
               scenario_yaw, scenario_ramp15, scenario_wall],
    'mecanum': [scenario_settle],
}
MECANUM_SKIPPED = ['forward', 'strafe', 'yaw', '15 deg ramp', 'wall']


def run_drive(drive):
    global CURRENT_DRIVE
    CURRENT_DRIVE = drive
    print('=' * 78)
    print(f'drive = {drive}')
    try:
        urdf = render_urdf(drive)
    except Exception as e:  # noqa: BLE001
        report('xacro render', False, f'exception: {e!r}')
        return
    if not urdf_has_drive(urdf, drive):
        skip('xacro drive arg', f'URDF rendered with drive:={drive} still looks like swerve '
             '(no `drive` xacro arg yet?); skipping this drivetrain')
        return
    sim = Sim(urdf, drive)
    try:
        print(f'URDF {urdf}\ntotal mass {sim.robot.mass:.2f} kg, CoM z = {sim.robot.com_z:.3f} m, '
              f'{len(sim.robot.jid)} joints, control {CTRL_RATE:.0f} Hz, physics {1 / DT:.0f} Hz')
        mass_ok = 15.0 <= sim.robot.mass <= 20.0 and 0.15 <= sim.robot.com_z <= 0.25
        report('mass 15..20 kg, CoM z 0.15..0.25', mass_ok, f'mass={sim.robot.mass:.2f} com_z={sim.robot.com_z:.3f}')
        if drive in FIXED_DRIVES:
            has_steer = any(n.endswith('_steer_joint') for n in sim.robot.jid)
            wheels = sorted(n for n in sim.robot.jid if n.endswith('_wheel_joint'))
            report('4 wheel joints, no steer joints', not has_steer and len(wheels) == 4,
                   f'wheels={wheels} steer={has_steer}')
        for sc in SCENARIOS[drive]:
            try:
                sc(sim)
            except Exception as e:  # noqa: BLE001
                report(sc.__name__, False, f'exception: {e!r}')
        if drive == 'mecanum':
            for name in MECANUM_SKIPPED:
                skip(name, 'mecanum roller friction is fixed in the body frame; PyBullet anisotropic '
                     'friction rotates with the wheel link -> not simulable here (kinematics unit-tested)')
    finally:
        sim.close()


def main():
    global VERBOSE, GUI
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--verbose', '-v', action='store_true', help='print every segment result')
    ap.add_argument('--gui', action='store_true', help='PyBullet GUI, roughly real time')
    ap.add_argument('--drive', default='all', choices=['swerve', 'xdrive', 'mecanum', 'all'],
                    help='drivetrain(s) to test (xacro arg drive), default all')
    args = ap.parse_args()
    VERBOSE, GUI = args.verbose, args.gui

    drives = ['swerve', 'xdrive', 'mecanum'] if args.drive == 'all' else [args.drive]
    for drive in drives:
        run_drive(drive)

    print('-' * 78)
    n_fail = 0
    for drive in drives:
        rows = [r for r in RESULTS if r[0] == drive]
        fails = [r for r in rows if not r[2]]
        n_fail += len(fails)
        print(f'{drive:8s}: {len(rows) - len(fails)}/{len(rows)} scenarios passed'
              + (f', {len(fails)} FAILED' if fails else ''))
    if n_fail:
        print(f'FAILED: {n_fail} of {len(RESULTS)} scenarios')
        for drive, name, ok, detail in RESULTS:
            if not ok:
                print(f'  - [{drive}] {name}: {detail}')
        sys.exit(1)
    print(f'ALL {len(RESULTS)} SCENARIOS PASSED')


if __name__ == '__main__':
    main()
