#!/usr/bin/env python3
"""Static model / config consistency check for sentry_sim (no ROS, no Gazebo needed).

Needs only python3 + the `xacro` pip package (+ xmllint if installed, `gz` optional).

    python3 test/check_model.py [--verbose]

What it checks (each line prints PASS/FAIL, exit status 1 on any FAIL):
  * URDF renders with xacro for the default args, with_odin1:=false and with_camera:=true
  * XML well-formedness of the rendered URDF and of worlds/*.sdf
  * every link has an <inertial> with mass > 0, a positive inertia diagonal that
    satisfies the triangle inequalities; total mass 15..20 kg; combined CoM height 0.15..0.25 m
  * wheel joints sit at (+/-0.18, +/-0.18, 0.065) in the base_footprint frame; unit joint axes;
    pitch joint limits match CONTRACT.md (lower < 0 < upper, effort > 0)
  * expected links / joints / frame ids exist (with and without the Odin1)
  * Gazebo systems in the URDF: 8 velocity JointControllers on swerve/<m>/steer_vel and
    swerve/<m>/wheel, 1 force-mode JointPositionController on pitch_joint (gimbal/pitch_cmd),
    JointStatePublisher, OdometryPublisher
  * Odin1 sensors: gpu_lidar 240x180 @ 10 Hz, range 0.2..30 m, frame `lidar`, topic consistent
    with config/gazebo_bridge.yaml; imu topic consistent with gazebo_bridge.yaml
  * every plugin / sensor topic in the URDF is bridged in the right direction, /cmd_vel is NOT bridged
  * worlds load Physics, UserCommands, SceneBroadcaster, Contact, Sensors (ogre2), Imu; physics type dart
    or ignored (gz-sim then uses its default engine, DART)
  * scripts/swerve_controller.py only references joint names that exist in the URDF
  * kinematics unit tests against sentry_sim/swerve_kinematics.py (IK / FK / choose_steer / steer_gain)
  * v0.4 drivetrains: the xacro is also rendered with drive:=mecanum and drive:=xdrive (WARN + skip if the
    xacro has no `drive` arg yet): exactly 4 continuous {m}_wheel_joint about Y, no steer joints, wheels at
    (+/-0.18, +/-0.18, 0.065), 4 JointControllers on swerve/<m>/wheel, anisotropic tyre friction
    (fdir1 present, mu1 < mu2); xdrive wheel yaw puts the rolling axis on the CCW tangent (-py, px)/|p|
  * mecanum / xdrive kinematics unit tests (wheel_dirs / fixed_wheel_targets / fixed_wheel_fk)
  * v0.5 CAD visuals: scripts/gen_visuals.py rpy <-> matrix round trip < 1e-9; gen_visuals.py run on a synthetic
    manifest (one turret part with an identity rotation, one pitch part yawed 90 deg) gives a parseable xacro whose
    visual origins match hand-computed values (turret xyz 0.117 -0.018 0.508, pitch z 0.026); the stub path (no
    manifest) yields empty macros; the URDF renders with cad_visuals:=true for all three drives with the box
    visuals of turret_link / pitch_link replaced by the mesh visuals and the collisions / joints unchanged
  * if `gz` is on PATH: `gz sdf -p` on the URDF and both worlds
"""
import argparse
import glob
import math
import os
import random
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)

MODULES = ['fl', 'fr', 'rl', 'rr']
WHEEL_R = 0.065
WHEEL_X = WHEEL_Y = 0.18
PITCH_LOWER, PITCH_UPPER = -0.4363, 0.4887

VERBOSE = False
RESULTS = []  # (name, ok, detail)


def check(name, ok, detail=''):
    RESULTS.append((name, bool(ok), detail))
    tag = 'PASS' if ok else 'FAIL'
    if VERBOSE or not ok:
        print(f'[{tag}] {name}' + (f'  -- {detail}' if detail else ''))
    else:
        print(f'[{tag}] {name}')
    return bool(ok)


def warn(name, detail=''):
    """A skipped check: printed, not counted as a failure."""
    print(f'[WARN] {name}' + (f'  -- {detail}' if detail else ''))


def vlog(msg):
    if VERBOSE:
        print('       ' + msg)


FIXED_DRIVES = ('mecanum', 'xdrive')
ROLLER_MU_MAX = 0.2  # mu along fdir1 (roller free direction) must be well below the grip mu


# ----------------------------------------------------------------------------- helpers
def rpy_to_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    # URDF: R = Rz(yaw) * Ry(pitch) * Rx(roll)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_vec(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def vec_add(a, b):
    return [x + y for x, y in zip(a, b)]


def floats(s, n=3, default=0.0):
    if s is None:
        return [default] * n
    vals = [float(t) for t in s.replace(',', ' ').split()]
    return vals if len(vals) == n else [default] * n


def origin_of(el):
    o = el.find('origin') if el is not None else None
    if o is None:
        return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    return floats(o.get('xyz')), floats(o.get('rpy'))


def render_urdf(mappings=None, visuals_path=None):
    """Render urdf/sentry.urdf.xacro with $(find sentry_sim) replaced by the package root.
    visuals_path: use this file instead of urdf/sentry_visuals.xacro (CAD visual macros)."""
    import xacro
    src_path = os.path.join(PKG, 'urdf', 'sentry.urdf.xacro')
    with open(src_path) as f:
        src = f.read()
    if visuals_path:
        src = src.replace('$(find sentry_sim)/urdf/sentry_visuals.xacro', os.path.abspath(visuals_path))
    src = src.replace('$(find sentry_sim)', PKG)
    tmpdir = tempfile.mkdtemp(prefix='sentry_check_')
    tmp_xacro = os.path.join(tmpdir, 'sentry.urdf.xacro')
    with open(tmp_xacro, 'w') as f:
        f.write(src)
    doc = xacro.process_file(tmp_xacro, mappings=mappings or {})
    xml = doc.toprettyxml(indent='  ')
    out = os.path.join(tmpdir, 'sentry.urdf')
    with open(out, 'w') as f:
        f.write(xml)
    return xml, out


def load_yaml_list(path):
    """config/gazebo_bridge.yaml is a flat list of flat dicts; use PyYAML if present, else a tiny parser."""
    with open(path) as f:
        text = f.read()
    try:
        import yaml
        data = yaml.safe_load(text)
        return data or []
    except ImportError:
        pass
    items, cur = [], None
    for raw in text.splitlines():
        line = raw.split('#', 1)[0].rstrip()
        if not line.strip():
            continue
        m = re.match(r'^\s*-\s+(\w+):\s*(.*)$', line)
        if m:
            cur = {m.group(1): m.group(2).strip().strip('"\'')}
            items.append(cur)
            continue
        m = re.match(r'^\s+(\w+):\s*(.*)$', line)
        if m and cur is not None:
            cur[m.group(1)] = m.group(2).strip().strip('"\'')
    return items


def norm_topic(t):
    return '/' + t.strip().lstrip('/') if t is not None else None


def xml_wellformed(path):
    if shutil.which('xmllint'):
        r = subprocess.run(['xmllint', '--noout', path], capture_output=True, text=True)
        return r.returncode == 0, (r.stderr.strip().splitlines() or [''])[0]
    try:
        ET.parse(path)
        return True, 'ElementTree'
    except ET.ParseError as e:
        return False, str(e)


# ----------------------------------------------------------------------------- URDF model
class Model:
    def __init__(self, xml):
        self.root = ET.fromstring(xml)
        self.links = {l.get('name'): l for l in self.root.findall('link')}
        self.joints = {j.get('name'): j for j in self.root.findall('joint')}
        self.children = {}  # parent -> [joint]
        for j in self.joints.values():
            self.children.setdefault(j.find('parent').get('link'), []).append(j)
        self.frames = self._frames()

    def _frames(self):
        """World (base_footprint) pose of every link frame at rest (all joint values 0)."""
        frames = {}
        if 'base_footprint' not in self.links:
            return frames
        eye = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        stack = [('base_footprint', [0.0, 0.0, 0.0], eye)]
        while stack:
            name, pos, rot = stack.pop()
            frames[name] = (pos, rot)
            for j in self.children.get(name, []):
                xyz, rpy = origin_of(j)
                cpos = vec_add(pos, mat_vec(rot, xyz))
                crot = mat_mul(rot, rpy_to_mat(*rpy))
                stack.append((j.find('child').get('link'), cpos, crot))
        return frames

    def joint_world_pos(self, jname):
        j = self.joints[jname]
        parent = j.find('parent').get('link')
        pos, rot = self.frames[parent]
        xyz, _ = origin_of(j)
        return vec_add(pos, mat_vec(rot, xyz))

    def gazebo_blocks(self):
        return self.root.findall('gazebo')

    def plugins(self):
        out = []
        for g in self.gazebo_blocks():
            for p in g.findall('plugin'):
                out.append(p)
        return out

    def sensors(self):
        out = []
        for g in self.gazebo_blocks():
            for s in g.findall('sensor'):
                out.append((g.get('reference'), s))
        return out


def check_inertials(model, label):
    bad = []
    total = 0.0
    com = [0.0, 0.0, 0.0]
    for name, link in model.links.items():
        inertial = link.find('inertial')
        if inertial is None:
            bad.append(f'{name}: no <inertial>')
            continue
        mass_el = inertial.find('mass')
        inertia = inertial.find('inertia')
        if mass_el is None or inertia is None:
            bad.append(f'{name}: inertial missing mass or inertia')
            continue
        m = float(mass_el.get('value'))
        if not m > 0:
            bad.append(f'{name}: mass {m} <= 0')
        try:
            ixx, iyy, izz = (float(inertia.get(k)) for k in ('ixx', 'iyy', 'izz'))
        except (TypeError, ValueError):
            bad.append(f'{name}: inertia diagonal not numeric')
            continue
        if not (ixx > 0 and iyy > 0 and izz > 0):
            bad.append(f'{name}: inertia diagonal not positive ({ixx:.3g},{iyy:.3g},{izz:.3g})')
        eps = 1e-12
        if not (ixx + iyy >= izz - eps and ixx + izz >= iyy - eps and iyy + izz >= ixx - eps):
            bad.append(f'{name}: inertia triangle inequality violated ({ixx:.3g},{iyy:.3g},{izz:.3g})')
        total += m
        if name in model.frames:
            pos, rot = model.frames[name]
            xyz, _ = origin_of(inertial)
            c = vec_add(pos, mat_vec(rot, xyz))
            com = vec_add(com, [m * x for x in c])
        else:
            bad.append(f'{name}: not reachable from base_footprint')
    check(f'{label}: all links have valid <inertial>', not bad, '; '.join(bad[:6]))
    check(f'{label}: total mass in [15, 20] kg', 15.0 <= total <= 20.0, f'total = {total:.3f} kg')
    if total > 0:
        cz = com[2] / total
        check(f'{label}: combined CoM z in [0.15, 0.25] m', 0.15 <= cz <= 0.25,
              f'CoM = ({com[0] / total:.3f}, {com[1] / total:.3f}, {cz:.3f}) m')


def check_structure(model, label, with_odin1, with_camera):
    expected_links = ['base_footprint', 'turret_link', 'pitch_link']
    expected_joints = ['pitch_joint']
    for m in MODULES:
        expected_links += [f'{m}_steer_link', f'{m}_wheel_link']
        expected_joints += [f'{m}_steer_joint', f'{m}_wheel_joint']
    if with_odin1:
        expected_links += ['odin1_link', 'lidar', 'imu']
    if with_camera:
        expected_links += ['camera_link', 'camera_optical']
    missing = [l for l in expected_links if l not in model.links]
    check(f'{label}: expected links exist', not missing, 'missing ' + ', '.join(missing))
    missing = [j for j in expected_joints if j not in model.joints]
    check(f'{label}: expected joints exist', not missing, 'missing ' + ', '.join(missing))
    if with_odin1:
        unexpected = [l for l in ('odin1_link', 'lidar', 'imu') if l not in model.links]
        check(f'{label}: frame ids lidar/imu/base_footprint/turret_link exist',
              not unexpected and 'base_footprint' in model.links and 'turret_link' in model.links,
              'missing ' + ', '.join(unexpected))
    else:
        present = [l for l in ('odin1_link', 'lidar', 'imu') if l in model.links]
        check(f'{label}: no Odin1 links when with_odin1:=false', not present, 'found ' + ', '.join(present))

    # frame chain
    chain_ok = True
    detail = []
    for child, parent in (('turret_link', 'base_footprint'), ('pitch_link', 'turret_link')):
        j = next((j for j in model.joints.values() if j.find('child').get('link') == child), None)
        if j is None or j.find('parent').get('link') != parent:
            chain_ok = False
            detail.append(f'{parent} -> {child} not found')
    if with_odin1:
        for child, parent in (('odin1_link', 'turret_link'), ('lidar', 'odin1_link'), ('imu', 'odin1_link')):
            j = next((j for j in model.joints.values() if j.find('child').get('link') == child), None)
            if j is None or j.find('parent').get('link') != parent:
                chain_ok = False
                detail.append(f'{parent} -> {child} not found')
    check(f'{label}: frame tree odom->base_footprint->turret_link->pitch_link (+odin1_link->lidar,imu)',
          chain_ok, '; '.join(detail))

    # wheel joint positions
    bad = []
    for m in MODULES:
        jn = f'{m}_wheel_joint'
        if jn not in model.joints:
            continue
        x, y, z = model.joint_world_pos(jn)
        ex = WHEEL_X if m[0] == 'f' else -WHEEL_X
        ey = WHEEL_Y if m[1] == 'l' else -WHEEL_Y
        if abs(z - WHEEL_R) > 1e-6 or abs(x - ex) > 1e-6 or abs(y - ey) > 1e-6:
            bad.append(f'{jn} at ({x:.4f},{y:.4f},{z:.4f}) expected ({ex},{ey},{WHEEL_R})')
        vlog(f'{jn}: ({x:.4f}, {y:.4f}, {z:.4f})')
    check(f'{label}: wheel joints at (+/-0.18, +/-0.18, r=0.065)', not bad, '; '.join(bad))

    # joint types and axes
    bad = []
    for jn, j in model.joints.items():
        t = j.get('type')
        if t in ('fixed', 'floating'):
            continue
        ax = j.find('axis')
        v = floats(ax.get('xyz') if ax is not None else '1 0 0')
        n = math.sqrt(sum(c * c for c in v))
        if abs(n - 1.0) > 1e-6:
            bad.append(f'{jn} axis {v} |axis|={n:.4f}')
    check(f'{label}: all joint axes unit length', not bad, '; '.join(bad))
    bad = []
    for m in MODULES:
        for kind, axis in (('steer', [0, 0, 1]), ('wheel', [0, 1, 0])):
            jn = f'{m}_{kind}_joint'
            j = model.joints.get(jn)
            if j is None:
                continue
            if j.get('type') != 'continuous':
                bad.append(f'{jn} type {j.get("type")}')
            ax = floats(j.find('axis').get('xyz')) if j.find('axis') is not None else [1, 0, 0]
            if any(abs(a - b) > 1e-9 for a, b in zip(ax, axis)):
                bad.append(f'{jn} axis {ax} expected {axis}')
    check(f'{label}: swerve joints continuous, steer about Z, wheel about Y', not bad, '; '.join(bad))

    # pitch joint
    pj = model.joints.get('pitch_joint')
    if pj is not None:
        lim = pj.find('limit')
        ok = pj.get('type') == 'revolute' and lim is not None
        detail = ''
        if ok:
            lo, up, eff = float(lim.get('lower', 'nan')), float(lim.get('upper', 'nan')), float(lim.get('effort', '0'))
            ax = floats(pj.find('axis').get('xyz')) if pj.find('axis') is not None else [1, 0, 0]
            ok = lo < 0 < up and eff > 0 and abs(lo - PITCH_LOWER) < 1e-3 and abs(up - PITCH_UPPER) < 1e-3 \
                and all(abs(a - b) < 1e-9 for a, b in zip(ax, [0, 1, 0]))
            detail = f'lower={lo:.4f} upper={up:.4f} effort={eff} axis={ax} (contract: {PITCH_LOWER}, {PITCH_UPPER}, axis Y)'
        check(f'{label}: pitch_joint revolute about Y, lower<0<upper matching CONTRACT, effort>0', ok, detail)


def check_plugins(model, label):
    plugins = model.plugins()
    by_name = {}
    for p in plugins:
        by_name.setdefault(p.get('name', ''), []).append(p)
    jc = by_name.get('gz::sim::systems::JointController', [])
    topics = {}
    for p in jc:
        jn = (p.findtext('joint_name') or '').strip()
        topics[jn] = norm_topic(p.findtext('topic'))
    bad = []
    if len(jc) != 8:
        bad.append(f'{len(jc)} JointController plugins (expected 8)')
    for m in MODULES:
        want = {f'{m}_steer_joint': f'/swerve/{m}/steer_vel', f'{m}_wheel_joint': f'/swerve/{m}/wheel'}
        for jn, t in want.items():
            if topics.get(jn) != t:
                bad.append(f'{jn}: topic {topics.get(jn)} expected {t}')
    for p in jc:
        if p.find('use_force_commands') is not None and (p.findtext('use_force_commands') or '').strip().lower() in ('1', 'true'):
            bad.append(f'{p.findtext("joint_name")}: JointController in force mode (expected velocity mode)')
    check(f'{label}: 8 velocity JointControllers on swerve/<m>/steer_vel and swerve/<m>/wheel', not bad, '; '.join(bad))

    jpc = by_name.get('gz::sim::systems::JointPositionController', [])
    bad = []
    if len(jpc) != 1:
        bad.append(f'{len(jpc)} JointPositionController plugins (expected 1)')
    for p in jpc:
        if (p.findtext('joint_name') or '').strip() != 'pitch_joint':
            bad.append(f'joint_name {p.findtext("joint_name")} expected pitch_joint')
        if norm_topic(p.findtext('topic')) != '/gimbal/pitch_cmd':
            bad.append(f'topic {p.findtext("topic")} expected gimbal/pitch_cmd')
        if p.find('use_velocity_commands') is not None:
            bad.append('has <use_velocity_commands> (must be force-mode PID)')
        for tag in ('p_gain', 'cmd_max', 'cmd_min'):
            if p.find(tag) is None:
                bad.append(f'missing <{tag}>')
    check(f'{label}: 1 force-mode JointPositionController on pitch_joint / gimbal/pitch_cmd', not bad, '; '.join(bad))

    check(f'{label}: JointStatePublisher present', 'gz::sim::systems::JointStatePublisher' in by_name)
    odom = by_name.get('gz::sim::systems::OdometryPublisher', [])
    bad = []
    if len(odom) != 1:
        bad.append(f'{len(odom)} OdometryPublisher plugins')
    for p in odom:
        if (p.findtext('odom_frame') or 'odom').strip() != 'odom':
            bad.append(f'odom_frame {p.findtext("odom_frame")}')
        if (p.findtext('robot_base_frame') or '').strip() != 'base_footprint':
            bad.append(f'robot_base_frame {p.findtext("robot_base_frame")} expected base_footprint')
    check(f'{label}: OdometryPublisher odom -> base_footprint', not bad, '; '.join(bad))
    return plugins


def check_fixed_drive(model, label, drive):
    """Structure / plugin / friction checks for the mecanum and xdrive wheel sets."""
    wheel_joints = [j for j in model.joints if j.endswith('_wheel_joint')]
    steer_joints = [j for j in model.joints if j.endswith('_steer_joint')]
    check(f'{label}: exactly 4 {{m}}_wheel_joint and no steer joints',
          sorted(wheel_joints) == sorted(f'{m}_wheel_joint' for m in MODULES) and not steer_joints,
          f'wheel joints {sorted(wheel_joints)}; steer joints {sorted(steer_joints)}')
    steer_links = [l for l in model.links if l.endswith('_steer_link')]
    check(f'{label}: no {{m}}_steer_link links', not steer_links, ', '.join(steer_links))

    bad = []
    for m in MODULES:
        jn = f'{m}_wheel_joint'
        j = model.joints.get(jn)
        if j is None:
            bad.append(f'{jn} missing')
            continue
        if j.get('type') != 'continuous':
            bad.append(f'{jn} type {j.get("type")}')
        ax = floats(j.find('axis').get('xyz')) if j.find('axis') is not None else [1, 0, 0]
        if any(abs(a - b) > 1e-9 for a, b in zip(ax, [0, 1, 0])):
            bad.append(f'{jn} axis {ax} expected [0, 1, 0]')
    check(f'{label}: wheel joints continuous about local Y', not bad, '; '.join(bad))

    bad = []
    for m in MODULES:
        jn = f'{m}_wheel_joint'
        if jn not in model.joints:
            continue
        x, y, z = model.joint_world_pos(jn)
        ex = WHEEL_X if m[0] == 'f' else -WHEEL_X
        ey = WHEEL_Y if m[1] == 'l' else -WHEEL_Y
        if abs(z - WHEEL_R) > 1e-6 or abs(x - ex) > 1e-6 or abs(y - ey) > 1e-6:
            bad.append(f'{jn} at ({x:.4f},{y:.4f},{z:.4f}) expected ({ex},{ey},{WHEEL_R})')
    check(f'{label}: wheel joints at (+/-0.18, +/-0.18, r=0.065)', not bad, '; '.join(bad))

    if drive == 'xdrive':
        # the wheel link's local X (rolling direction) must be the CCW tangent (-py, px)/|p| in the body frame
        bad = []
        for m in MODULES:
            jn = f'{m}_wheel_joint'
            if jn not in model.joints:
                continue
            child = model.joints[jn].find('child').get('link')
            if child not in model.frames:
                bad.append(f'{child} not in frame tree')
                continue
            (px, py, _), rot = model.frames[child]
            dx, dy, dz = mat_vec(rot, [1.0, 0.0, 0.0])
            n = math.hypot(px, py)
            want = (-py / n, px / n) if n > 1e-9 else (1.0, 0.0)
            if abs(dx - want[0]) > 1e-6 or abs(dy - want[1]) > 1e-6 or abs(dz) > 1e-6:
                bad.append(f'{m}: local X -> ({dx:.4f},{dy:.4f},{dz:.4f}) expected CCW tangent ({want[0]:.4f},{want[1]:.4f},0)')
            vlog(f'{jn}: rolling dir ({dx:.4f}, {dy:.4f}, {dz:.4f})')
        check(f'{label}: xdrive wheel yaw puts local X (rolling dir) on the CCW tangent (-py, px)/|p|',
              not bad, '; '.join(bad))
    else:
        bad = []
        for m in MODULES:
            jn = f'{m}_wheel_joint'
            if jn not in model.joints:
                continue
            child = model.joints[jn].find('child').get('link')
            if child not in model.frames:
                continue
            _, rot = model.frames[child]
            ax = mat_vec(rot, [0.0, 1.0, 0.0])
            if abs(ax[0]) > 1e-6 or abs(abs(ax[1]) - 1.0) > 1e-6 or abs(ax[2]) > 1e-6:
                bad.append(f'{m}: axle -> ({ax[0]:.4f},{ax[1]:.4f},{ax[2]:.4f}) expected +/-Y')
        check(f'{label}: mecanum wheel axles along body Y', not bad, '; '.join(bad))

    # anisotropic tyre friction: fdir1 given, mu1 (along fdir1 = roller free direction) < mu2 (grip)
    by_ref = {}
    for g in model.gazebo_blocks():
        ref = g.get('reference')
        if ref:
            by_ref.setdefault(ref, []).append(g)
    bad = []
    for m in MODULES:
        jn = f'{m}_wheel_joint'
        if jn not in model.joints:
            continue
        link = model.joints[jn].find('child').get('link')
        blocks = by_ref.get(link, [])
        fdir = next((g.findtext('fdir1') for g in blocks if g.find('fdir1') is not None), None)
        mu1 = next((g.findtext('mu1') for g in blocks if g.find('mu1') is not None), None)
        mu2 = next((g.findtext('mu2') for g in blocks if g.find('mu2') is not None), None)
        if fdir is None or len(floats(fdir)) != 3:
            bad.append(f'{link}: no <fdir1>')
        try:
            mu1f, mu2f = float(mu1), float(mu2)
        except (TypeError, ValueError):
            bad.append(f'{link}: mu1/mu2 missing ({mu1}, {mu2})')
            continue
        if not (mu1f < mu2f and mu1f <= ROLLER_MU_MAX):
            bad.append(f'{link}: mu1={mu1f} mu2={mu2f} expected mu1 (roller free dir) < mu2 (grip), mu1 <= {ROLLER_MU_MAX}')
        vlog(f'{link}: fdir1={fdir} mu1={mu1} mu2={mu2}')
    check(f'{label}: wheel <gazebo> blocks have <fdir1> and mu1 < mu2 (anisotropic roller friction)', not bad, '; '.join(bad))

    # plugins: 4 velocity JointControllers on swerve/<m>/wheel, none on steer
    plugins = model.plugins()
    jc = [p for p in plugins if p.get('name') == 'gz::sim::systems::JointController']
    topics = {(p.findtext('joint_name') or '').strip(): norm_topic(p.findtext('topic')) for p in jc}
    bad = []
    if len(jc) != 4:
        bad.append(f'{len(jc)} JointController plugins (expected 4)')
    for m in MODULES:
        if topics.get(f'{m}_wheel_joint') != f'/swerve/{m}/wheel':
            bad.append(f'{m}_wheel_joint: topic {topics.get(f"{m}_wheel_joint")} expected /swerve/{m}/wheel')
    for p in jc:
        if (p.findtext('use_force_commands') or '').strip().lower() in ('1', 'true'):
            bad.append(f'{p.findtext("joint_name")}: force mode (expected velocity)')
    stale = [t for t in topics.values() if t and t.endswith('/steer_vel')]
    if stale:
        bad.append(f'steer_vel controllers present: {stale}')
    check(f'{label}: 4 velocity JointControllers on swerve/<m>/wheel, none on steer', not bad, '; '.join(bad))
    return plugins


def check_sensors(model, label, bridge, with_camera):
    sensors = model.sensors()
    lidar = [(ref, s) for ref, s in sensors if s.get('type') == 'gpu_lidar']
    imu = [(ref, s) for ref, s in sensors if s.get('type') == 'imu']
    bridge_by_ros = {norm_topic(e.get('ros_topic_name')): e for e in bridge}

    bad = []
    if len(lidar) != 1:
        bad.append(f'{len(lidar)} gpu_lidar sensors (expected 1)')
    for ref, s in lidar:
        if ref != 'lidar':
            bad.append(f'lidar sensor attached to {ref} (expected link lidar)')
        if (s.findtext('gz_frame_id') or '').strip() != 'lidar':
            bad.append(f'gz_frame_id {s.findtext("gz_frame_id")} expected lidar')
        try:
            ur = float(s.findtext('update_rate'))
            hs = int(float(s.findtext('lidar/scan/horizontal/samples')))
            vs = int(float(s.findtext('lidar/scan/vertical/samples')))
            rmin = float(s.findtext('lidar/range/min'))
            rmax = float(s.findtext('lidar/range/max'))
        except (TypeError, ValueError) as e:
            bad.append(f'lidar spec unreadable: {e}')
            continue
        if abs(ur - 10) > 1e-9:
            bad.append(f'update_rate {ur} expected 10 (Odin1 default frame rate)')
        if (hs, vs) != (240, 180):
            bad.append(f'samples {hs}x{vs} expected 240x180')
        if abs(rmin - 0.2) > 1e-9 or abs(rmax - 30.0) > 1e-9:
            bad.append(f'range {rmin}..{rmax} expected 0.2..30')
        topic = norm_topic(s.findtext('topic'))
        # The bridge feeds odin1_cloud_relay.py, which publishes /odin1/cloud_raw.
        entry = bridge_by_ros.get('/arc/sim/odin1/cloud_gz')
        if entry is None:
            bad.append('gazebo_bridge.yaml has no entry for ROS /arc/sim/odin1/cloud_gz')
        elif norm_topic(entry.get('gz_topic_name')) != topic + '/points':
            bad.append(f'sensor topic {topic} + /points != bridge gz topic {entry.get("gz_topic_name")}')
        elif entry.get('direction') != 'GZ_TO_ROS':
            bad.append(f'/arc/sim/odin1/cloud_gz direction {entry.get("direction")}')
        vlog(f'lidar: topic {topic}, {hs}x{vs} @ {ur} Hz, range {rmin}..{rmax}')
    check(f'{label}: Odin1 gpu_lidar spec + topic consistent with gazebo_bridge.yaml', not bad, '; '.join(bad))

    bad = []
    if len(imu) != 1:
        bad.append(f'{len(imu)} imu sensors (expected 1)')
    for ref, s in imu:
        if ref != 'imu' or (s.findtext('gz_frame_id') or '').strip() != 'imu':
            bad.append(f'imu sensor on {ref} / gz_frame_id {s.findtext("gz_frame_id")} (expected imu)')
        topic = norm_topic(s.findtext('topic'))
        entry = bridge_by_ros.get('/odin1/imu')
        if entry is None:
            bad.append('gazebo_bridge.yaml has no entry for ROS /odin1/imu')
        elif norm_topic(entry.get('gz_topic_name')) != topic:
            bad.append(f'imu topic {topic} != bridge gz topic {entry.get("gz_topic_name")}')
        elif entry.get('direction') != 'GZ_TO_ROS':
            bad.append(f'/odin1/imu direction {entry.get("direction")}')
    check(f'{label}: Odin1 imu sensor topic consistent with gazebo_bridge.yaml', not bad, '; '.join(bad))

    if with_camera:
        cam = [(ref, s) for ref, s in sensors if s.get('type') == 'camera']
        bad = []
        if len(cam) != 1:
            bad.append(f'{len(cam)} camera sensors (expected 1)')
        for ref, s in cam:
            topic = norm_topic(s.findtext('topic'))
            img = bridge_by_ros.get('/camera/image')
            info = bridge_by_ros.get('/camera/camera_info')
            if img is None or norm_topic(img.get('gz_topic_name')) != topic or img.get('direction') != 'GZ_TO_ROS':
                bad.append(f'/camera/image bridge entry missing or gz topic != {topic}')
            # gz-sensors8 CameraSensor::AdvertiseInfo replaces the last segment.
            expected_info = topic.rsplit('/', 1)[0] + '/camera_info'
            if info is None or norm_topic(info.get('gz_topic_name')) != expected_info or info.get('direction') != 'GZ_TO_ROS':
                bad.append(f'/camera/camera_info bridge gz topic must be {expected_info}')
        check(f'{label}: camera sensor topics consistent with gazebo_bridge.yaml', not bad, '; '.join(bad))
    return sensors


def check_bridge_coverage(model, label, bridge, plugins, sensors):
    by_gz = {}
    for e in bridge:
        by_gz.setdefault(norm_topic(e.get('gz_topic_name')), []).append(e)
    bad = []
    # command topics from plugins
    for p in plugins:
        t = p.findtext('topic')
        if t is None:
            continue
        t = norm_topic(t)
        name = p.get('name', '')
        want_dir = 'GZ_TO_ROS' if name.endswith(('JointStatePublisher', 'OdometryPublisher')) else 'ROS_TO_GZ'
        entries = by_gz.get(t, [])
        if not entries:
            bad.append(f'plugin topic {t} not bridged')
        elif not any(e.get('direction') == want_dir for e in entries):
            bad.append(f'{t} direction {[e.get("direction") for e in entries]} expected {want_dir}')
    for p in plugins:
        if p.get('name', '').endswith('OdometryPublisher'):
            for tag, want in (('odom_topic', '/odom'), ('tf_topic', '/tf')):
                t = norm_topic(p.findtext(tag) or want.lstrip('/'))
                entries = by_gz.get(t, [])
                if not entries or not any(e.get('direction') == 'GZ_TO_ROS' for e in entries):
                    bad.append(f'{tag} {t} not bridged GZ_TO_ROS')
    # sensor topics
    for ref, s in sensors:
        t = s.findtext('topic')
        if t is None:
            continue
        t = norm_topic(t)
        if s.get('type') == 'gpu_lidar':
            t = t + '/points'
        entries = by_gz.get(t, [])
        if not entries:
            bad.append(f'sensor topic {t} not bridged')
        elif not any(e.get('direction') == 'GZ_TO_ROS' for e in entries):
            bad.append(f'{t} direction {[e.get("direction") for e in entries]} expected GZ_TO_ROS')
    check(f'{label}: every URDF plugin/sensor topic is bridged in the right direction', not bad, '; '.join(bad))


def check_bridge_static(bridge):
    ros_topics = [norm_topic(e.get('ros_topic_name')) for e in bridge]
    check('gazebo_bridge.yaml: /cmd_vel is NOT bridged (ROS only, consumed by swerve_controller)',
          '/cmd_vel' not in ros_topics and '/cmd_vel' not in [norm_topic(e.get('gz_topic_name')) for e in bridge])
    bad = []
    for e in bridge:
        for k in ('ros_topic_name', 'gz_topic_name', 'ros_type_name', 'gz_type_name', 'direction'):
            if k not in e:
                bad.append(f'{e.get("ros_topic_name")}: missing {k}')
        if e.get('direction') not in ('GZ_TO_ROS', 'ROS_TO_GZ', 'BIDIRECTIONAL'):
            bad.append(f'{e.get("ros_topic_name")}: bad direction {e.get("direction")}')
    check('gazebo_bridge.yaml: every entry complete with a valid direction', not bad, '; '.join(bad[:5]))
    by_ros = {norm_topic(e.get('ros_topic_name')): e for e in bridge}
    expect = {
        '/clock': ('GZ_TO_ROS', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock'),
        '/robot/odometry': ('GZ_TO_ROS', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'),
        '/tf': ('GZ_TO_ROS', 'tf2_msgs/msg/TFMessage', 'gz.msgs.Pose_V'),
        '/joint_states': ('GZ_TO_ROS', 'sensor_msgs/msg/JointState', 'gz.msgs.Model'),
        '/gimbal/pitch_cmd': ('ROS_TO_GZ', 'std_msgs/msg/Float64', 'gz.msgs.Double'),
        '/arc/sim/odin1/cloud_gz': ('GZ_TO_ROS', 'sensor_msgs/msg/PointCloud2', 'gz.msgs.PointCloudPacked'),
        '/odin1/imu': ('GZ_TO_ROS', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
    }
    for m in MODULES:
        expect[f'/swerve/{m}/steer_vel'] = ('ROS_TO_GZ', 'std_msgs/msg/Float64', 'gz.msgs.Double')
        expect[f'/swerve/{m}/wheel'] = ('ROS_TO_GZ', 'std_msgs/msg/Float64', 'gz.msgs.Double')
    bad = []
    for t, (d, rt, gt) in expect.items():
        e = by_ros.get(t)
        if e is None:
            bad.append(f'{t} missing')
        elif (e.get('direction'), e.get('ros_type_name'), e.get('gz_type_name')) != (d, rt, gt):
            bad.append(f'{t}: {e.get("direction")}/{e.get("ros_type_name")}/{e.get("gz_type_name")}')
    check('gazebo_bridge.yaml: CONTRACT topics present with the right types and directions', not bad, '; '.join(bad[:6]))
    stale = [t for t in by_ros if re.match(r'^/swerve/\w+/steer$', t)]
    check('gazebo_bridge.yaml: no stale /swerve/<m>/steer (angle) topics', not stale, ', '.join(stale))


def check_worlds():
    worlds = sorted(glob.glob(os.path.join(PKG, 'worlds', '*.sdf')))
    check('worlds: arc_arena.sdf, arc_2027_3v3.sdf, arc_sentry_tournament.sdf and test_arena.sdf exist',
          {os.path.basename(w) for w in worlds} >= {'arc_arena.sdf', 'arc_2027_3v3.sdf',
                                                    'arc_sentry_tournament.sdf', 'test_arena.sdf'},
          ', '.join(os.path.basename(w) for w in worlds))
    need = {'Physics', 'UserCommands', 'SceneBroadcaster', 'Contact', 'Sensors', 'Imu'}
    for w in worlds:
        base = os.path.basename(w)
        ok, detail = xml_wellformed(w)
        check(f'worlds/{base}: XML well-formed', ok, detail)
        if not ok:
            continue
        root = ET.parse(w).getroot()
        world = root.find('world')
        if world is None:
            check(f'worlds/{base}: has <world>', False)
            continue
        names = {p.get('name', '').split('::')[-1] for p in world.findall('plugin')}
        missing = need - names
        sensors = [p for p in world.findall('plugin') if p.get('name', '').endswith('Sensors')]
        engine = sensors[0].findtext('render_engine') if sensors else None
        check(f'worlds/{base}: systems {sorted(need)} loaded, Sensors render_engine ogre2',
              not missing and (engine or '').strip() == 'ogre2',
              (f'missing {sorted(missing)}; ' if missing else '') + f'render_engine={engine}')
        phys = world.find('physics')
        check(f'worlds/{base}: physics type dart (or ignored = default DART)',
              phys is not None and phys.get('type') in ('dart', 'ignored'),
              f'type={phys.get("type") if phys is not None else None}')
    return worlds


def check_controller_joint_names(model):
    path = os.path.join(PKG, 'scripts', 'swerve_controller.py')
    if not os.path.exists(path):
        check('scripts/swerve_controller.py exists', False)
        return
    src = open(path).read()
    refs = set()
    # literal fl_steer_joint, f-string {m}_steer_joint, or suffix matching ('_steer_joint', <m>_steer_joint):
    # anything that is not a concrete module name expands to all four modules.
    for m in re.finditer(r"(\{[^}]*\}|<\w+>|[a-z]{2}|)_(steer|wheel)_joint", src):
        prefix, kind = m.group(1), m.group(2)
        if prefix not in MODULES:
            for mod in MODULES:
                refs.add(f'{mod}_{kind}_joint')
        else:
            refs.add(f'{prefix}_{kind}_joint')
    if 'pitch_joint' in src:
        refs.add('pitch_joint')
    missing = sorted(r for r in refs if r not in model.joints)
    check('scripts/swerve_controller.py references only joint names that exist in the URDF',
          refs and not missing, ('missing ' + ', '.join(missing)) if missing else f'{len(refs)} joint names referenced')
    check('scripts/swerve_controller.py publishes swerve/<m>/steer_vel and swerve/<m>/wheel',
          'steer_vel' in src and re.search(r"swerve/\{?\w+\}?/wheel", src) is not None,
          'steer_vel not found' if 'steer_vel' not in src else '')
    check('scripts/swerve_controller.py imports sentry_sim.swerve_kinematics',
          'swerve_kinematics' in src)


def check_kinematics():
    try:
        from sentry_sim import swerve_kinematics as sk
    except Exception as e:  # noqa: BLE001
        check('kinematics: import sentry_sim.swerve_kinematics', False, repr(e))
        return
    check('kinematics: import sentry_sim.swerve_kinematics', True)
    r = WHEEL_R
    tol = 1e-9
    for fn in ('MODULES', 'module_positions', 'module_targets', 'choose_steer', 'wrap', 'steer_gain', 'forward_kinematics'):
        if not hasattr(sk, fn):
            check(f'kinematics: module exposes {fn}', False)
            return
    check('kinematics: MODULES == [fl, fr, rl, rr]', list(sk.MODULES) == MODULES, str(sk.MODULES))
    pos = sk.module_positions(WHEEL_X, WHEEL_Y)
    check('kinematics: module_positions layout fl=(+,+) fr=(+,-) rl=(-,+) rr=(-,-)',
          pos == {'fl': (WHEEL_X, WHEEL_Y), 'fr': (WHEEL_X, -WHEEL_Y), 'rl': (-WHEEL_X, WHEEL_Y), 'rr': (-WHEEL_X, -WHEEL_Y)},
          str(pos))

    t = sk.module_targets(1.0, 0.0, 0.0, pos, r)
    bad = [m for m in MODULES if abs(t[m][0]) > tol or abs(t[m][1] - 1.0 / r) > tol]
    check('kinematics: pure forward -> all steer 0, wheel v/r', not bad, str(t) if bad else '')

    t = sk.module_targets(0.0, 0.0, 2.0, pos, r)
    bad = []
    for m in MODULES:
        px, py = pos[m]
        want = math.atan2(px, -py)
        if abs(sk.wrap(t[m][0] - want)) > tol or abs(t[m][1] - 2.0 * math.hypot(px, py) / r) > tol:
            bad.append(f'{m}: {t[m]} expected ({want:.4f}, {2.0 * math.hypot(px, py) / r:.4f})')
    check('kinematics: pure yaw -> tangential steer angles, equal wheel speeds', not bad, '; '.join(bad))

    rng = random.Random(7)
    worst = 0.0
    for _ in range(50):
        v = (rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-6, 6))
        tg = sk.module_targets(*v, pos, r)
        steer = {m: tg[m][0] for m in MODULES}
        ww = {m: tg[m][1] for m in MODULES}
        # flip half the modules to exercise sign handling
        for m in ('fr', 'rl'):
            steer[m] = sk.wrap(steer[m] + math.pi)
            ww[m] = -ww[m]
        fk = sk.forward_kinematics(steer, ww, pos, r)
        worst = max(worst, max(abs(a - b) for a, b in zip(fk, v)))
    check('kinematics: FK(IK(v)) round trip < 1e-9 for 50 random v', worst < 1e-9, f'worst error {worst:.2e}')

    cmd, flip = sk.choose_steer(math.radians(170), 0.0, 0.0)
    ok1 = flip == -1 and abs(cmd - math.radians(-10)) < 1e-9
    cmd2, flip2 = sk.choose_steer(math.radians(80), 0.0, 0.0)
    ok2 = flip2 == 1 and abs(cmd2 - math.radians(80)) < 1e-9
    cur = 4 * math.pi + 0.2
    cmd3, flip3 = sk.choose_steer(math.pi - 0.1, cur, cur)
    ok3 = flip3 == -1 and abs(cmd3 - (cur - 0.3)) < 1e-9
    check('kinematics: choose_steer picks the <90 deg option, flips sign, stays unwrapped',
          ok1 and ok2 and ok3, f'170->({cmd:.4f},{flip}) 80->({cmd2:.4f},{flip2}) multiturn->({cmd3:.4f},{flip3})')

    ok = sk.steer_gain(0.0, 0.35) == 1.0 and abs(sk.steer_gain(math.pi / 2, 0.35)) < 1e-12 \
        and abs(sk.steer_gain(math.pi / 3, 0.35) - 0.5) < 1e-9 and sk.steer_gain(math.pi, 0.35) == 0.0
    check('kinematics: steer_gain(0)=1, steer_gain(pi/2)=0, cos in between, clamped at 0', ok)
    ok = abs(sk.wrap(3 * math.pi) - math.pi) < 1e-9 and abs(sk.wrap(-math.pi) - math.pi) < 1e-9 and abs(sk.wrap(0.3) - 0.3) < 1e-12
    check('kinematics: wrap -> (-pi, pi]', ok)


def check_fixed_kinematics():
    try:
        from sentry_sim import swerve_kinematics as sk
    except Exception as e:  # noqa: BLE001
        check('kinematics(fixed): import sentry_sim.swerve_kinematics', False, repr(e))
        return
    for fn in ('wheel_dirs', 'fixed_wheel_targets', 'fixed_wheel_fk'):
        if not hasattr(sk, fn):
            check(f'kinematics(fixed): module exposes {fn}', False)
            return
    check('kinematics(fixed): module exposes wheel_dirs / fixed_wheel_targets / fixed_wheel_fk', True)
    r = WHEEL_R
    tol = 1e-9
    pos = sk.module_positions(WHEEL_X, WHEEL_Y)
    L = WHEEL_X + WHEEL_Y
    s2 = 1.0 / math.sqrt(2.0)

    w = sk.fixed_wheel_targets('mecanum', 1.0, 0.0, 0.0, pos, r)
    check('kinematics(mecanum): pure forward -> all wheels v/r',
          all(abs(w[m] - 1.0 / r) < tol for m in MODULES), str(w))
    w = sk.fixed_wheel_targets('mecanum', 0.0, 1.0, 0.0, pos, r)
    check('kinematics(mecanum): pure strafe left -> fl,rr = -v/r ; fr,rl = +v/r',
          abs(w['fl'] + 1 / r) < tol and abs(w['rr'] + 1 / r) < tol and abs(w['fr'] - 1 / r) < tol and abs(w['rl'] - 1 / r) < tol,
          str(w))
    w = sk.fixed_wheel_targets('mecanum', 0.0, 0.0, 2.0, pos, r)
    check('kinematics(mecanum): pure yaw -> (-,+,-,+) * (lx+ly)*wz/r',
          all(abs(w[m] - sg * L * 2.0 / r) < tol for m, sg in zip(MODULES, (-1, 1, -1, 1))), str(w))
    check('kinematics(mecanum): wheel_dirs all (1, 0)',
          sk.wheel_dirs('mecanum', pos) == {m: (1.0, 0.0) for m in MODULES})

    d = sk.wheel_dirs('xdrive', pos)
    want = {'fl': (-s2, s2), 'fr': (s2, s2), 'rl': (-s2, -s2), 'rr': (s2, -s2)}
    check('kinematics(xdrive): wheel_dirs = CCW tangent (-py, px)/|p|',
          all(abs(d[m][0] - want[m][0]) < tol and abs(d[m][1] - want[m][1]) < tol for m in MODULES), str(d))
    w = sk.fixed_wheel_targets('xdrive', 1.0, 0.0, 0.0, pos, r)
    check('kinematics(xdrive): pure forward -> fl,rl = -v/(sqrt2 r) ; fr,rr = +v/(sqrt2 r)',
          all(abs(w[m] - sg * s2 / r) < tol for m, sg in zip(MODULES, (-1, 1, -1, 1))), str(w))
    w = sk.fixed_wheel_targets('xdrive', 0.0, 1.0, 0.0, pos, r)
    check('kinematics(xdrive): pure strafe left -> fl,fr = +v/(sqrt2 r) ; rl,rr = -v/(sqrt2 r)',
          all(abs(w[m] - sg * s2 / r) < tol for m, sg in zip(MODULES, (1, 1, -1, -1))), str(w))
    w = sk.fixed_wheel_targets('xdrive', 0.0, 0.0, 2.0, pos, r)
    check('kinematics(xdrive): pure CCW yaw -> all wheels +wz*|p|/r',
          all(abs(w[m] - 2.0 * math.hypot(*pos[m]) / r) < tol for m in MODULES), str(w))

    rng = random.Random(13)
    for drive in FIXED_DRIVES:
        worst = 0.0
        for _ in range(50):
            v = (rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-6, 6))
            fk = sk.fixed_wheel_fk(drive, sk.fixed_wheel_targets(drive, *v, pos, r), pos, r)
            worst = max(worst, max(abs(a - b) for a, b in zip(fk, v)))
        check(f'kinematics({drive}): FK(IK(v)) round trip < 1e-9 for 50 random v', worst < 1e-9, f'worst error {worst:.2e}')
        check(f'kinematics({drive}): FK of all-zero wheels -> (0, 0, 0)',
              sk.fixed_wheel_fk(drive, {m: 0.0 for m in MODULES}, pos, r) == (0.0, 0.0, 0.0))


CAD_C2R = [0.017, 0.482, 0.208]      # frames.cad_to_robot_translation used by the synthetic manifest
CAD_PITCH_ORIGIN = [0.0, 0.0, 0.482]
XACRO_NS = '{http://www.ros.org/wiki/xacro}'


def _synthetic_manifest(path):
    """Two occurrences: turret part with identity rotation, pitch part yawed +90 deg, same translation."""
    import json
    c, s = math.cos(math.pi / 2), math.sin(math.pi / 2)
    man = {
        'source': 'check_model synthetic', 'exported': '2026-09-25T00:00:00Z', 'units': 'm',
        'frames': {'cad_to_robot_translation': CAD_C2R, 'pitch_link_origin_robot': CAD_PITCH_ORIGIN},
        'occurrences': [
            {'name': '底盘板 1', 'link': 'turret_link', 'file': 'parts/p000.stl',
             'transform': [1, 0, 0, 0.1, 0, 1, 0, -0.5, 0, 0, 1, 0.3, 0, 0, 0, 1],
             'bbox_cad': [[-0.2, -0.7, -0.2], [0.2, -0.3, 0.4]]},
            {'name': 'pitch part--2', 'link': 'pitch_link', 'file': 'parts/p001.stl',
             'transform': [c, -s, 0, 0.1, s, c, 0, -0.5, 0, 0, 1, 0.3, 0, 0, 0, 1],
             'bbox_cad': [[-0.1, -0.6, 0.25], [0.1, -0.4, 0.35]]},
        ]}
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(man, f, ensure_ascii=False)


def _visual_origin(visual):
    xyz, rpy = origin_of(visual)
    mesh = visual.find('geometry/mesh')
    return xyz, rpy, (mesh.get('filename') if mesh is not None else None)


def check_cad_visuals(default_model):
    """scripts/gen_visuals.py + the cad_visuals xacro arg (CONTRACT v0.5 meshes)."""
    script = os.path.join(PKG, 'scripts', 'gen_visuals.py')
    if not os.path.isfile(script):
        check('cad: scripts/gen_visuals.py exists', False)
        return
    sys.path.insert(0, os.path.join(PKG, 'scripts'))
    try:
        import gen_visuals as gv
    except Exception as e:  # noqa: BLE001
        check('cad: import scripts/gen_visuals.py', False, repr(e))
        return
    check('cad: import scripts/gen_visuals.py', True)
    worst = gv.self_test()
    check('cad: rpy -> matrix -> rpy round trip < 1e-9 (incl. gimbal lock)', worst < 1e-9, f'worst {worst:.2e}')
    # explicit gimbal-lock extraction
    R = gv.rpy_to_mat(0.3, math.pi / 2, 0.7)
    r2 = gv.mat_to_rpy(R)
    check('cad: gimbal-lock extraction rebuilds the same matrix with yaw = 0',
          abs(r2[2]) < 1e-12 and gv.mat_diff(R, gv.rpy_to_mat(*r2)) < 1e-9, f'rpy {tuple(round(v, 4) for v in r2)}')

    tmpdir = tempfile.mkdtemp(prefix='sentry_cad_')
    manifest = os.path.join(tmpdir, 'manifest.json')
    out = os.path.join(tmpdir, 'synthetic_visuals.xacro')
    _synthetic_manifest(manifest)
    r = subprocess.run([sys.executable, script, '--manifest', manifest, '--out', out], capture_output=True, text=True)
    check('cad: gen_visuals.py --manifest/--out runs on a synthetic manifest', r.returncode == 0 and os.path.isfile(out),
          (r.stdout + r.stderr).strip().splitlines()[-1] if (r.stdout + r.stderr).strip() else '')
    if r.returncode != 0 or not os.path.isfile(out):
        return
    r = subprocess.run([sys.executable, script, '--manifest', manifest, '--check'], capture_output=True, text=True)
    check('cad: gen_visuals.py --check validates the synthetic manifest and prints robot-frame bboxes',
          r.returncode == 0 and 'turret_link' in r.stdout and 'bbox in ROBOT frame' in r.stdout,
          (r.stdout + r.stderr).strip().splitlines()[-1] if (r.stdout + r.stderr).strip() else '')

    ok, detail = xml_wellformed(out)
    check('cad: generated xacro is well-formed XML', ok, detail)
    if not ok:
        return
    with open(out, encoding='utf-8') as f:
        text = f.read()
    check('cad: generated XML comments contain no "--" and keep the original part name',
          '底盘板 1' in text and not re.search(r'<!--(?:(?!-->).)*?[^!]--(?!>)', text, re.S))
    root = ET.parse(out).getroot()
    macros = {m.get('name'): m for m in root.findall(f'{XACRO_NS}macro')}
    check('cad: macros cad_visuals_turret and cad_visuals_pitch present',
          set(macros) == {'cad_visuals_turret', 'cad_visuals_pitch'}, str(sorted(macros)))
    bad = []
    expect = {
        'cad_visuals_turret': ('cad_0', [0.117, -0.018, 0.508], [0.0, 0.0, 0.0], 'cad/parts/p000.stl'),
        'cad_visuals_pitch': ('cad_1', [0.117, -0.018, 0.026], [0.0, 0.0, math.pi / 2], 'cad/parts/p001.stl'),
    }
    for mname, (vname, exyz, erpy, efile) in expect.items():
        m = macros.get(mname)
        if m is None:
            continue
        visuals = m.findall('visual')
        if len(visuals) != 1 or visuals[0].get('name') != vname:
            bad.append(f'{mname}: visuals {[v.get("name") for v in visuals]} expected [{vname}]')
            continue
        xyz, rpy, fname = _visual_origin(visuals[0])
        if any(abs(a - b) > 1e-6 for a, b in zip(xyz, exyz)):
            bad.append(f'{vname}: xyz {xyz} expected {exyz}')
        if any(abs(a - b) > 1e-6 for a, b in zip(rpy, erpy)):
            bad.append(f'{vname}: rpy {rpy} expected {erpy}')
        if not fname or not fname.startswith('${mesh_dir}/') or not fname.endswith(efile):
            bad.append(f'{vname}: mesh filename {fname} expected ${{mesh_dir}}/{efile}')
        if visuals[0].find('material/color') is None:
            bad.append(f'{vname}: no material colour')
    check('cad: visual origins match hand-computed values (turret 0.117 -0.018 0.508; pitch z 0.026, yaw pi/2)',
          not bad, '; '.join(bad))

    # stub path: no manifest -> empty macros
    stub = os.path.join(tmpdir, 'stub.xacro')
    r = subprocess.run([sys.executable, script, '--manifest', os.path.join(tmpdir, 'nope.json'), '--out', stub],
                       capture_output=True, text=True)
    stub_ok = r.returncode == 0 and os.path.isfile(stub)
    if stub_ok:
        sroot = ET.parse(stub).getroot()
        smacros = {m.get('name'): m for m in sroot.findall(f'{XACRO_NS}macro')}
        stub_ok = set(smacros) == {'cad_visuals_turret', 'cad_visuals_pitch'} and \
            all(len(list(m)) == 0 for m in smacros.values())
    check('cad: missing manifest -> stub xacro with two empty macros + hint', stub_ok and 'import_cad_meshes' in r.stdout,
          (r.stdout + r.stderr).strip().splitlines()[-1] if (r.stdout + r.stderr).strip() else '')
    committed = os.path.join(PKG, 'urdf', 'sentry_visuals.xacro')
    check('cad: urdf/sentry_visuals.xacro exists (stub or generated)', os.path.isfile(committed))

    # full URDF with cad_visuals:=true using the synthetic visuals, for every drive
    for drive in ('swerve',) + FIXED_DRIVES:
        label = f'cad drive={drive}'
        try:
            xml_on, path_on = render_urdf({'drive': drive, 'cad_visuals': 'true'}, visuals_path=out)
            xml_off, _ = render_urdf({'drive': drive, 'cad_visuals': 'false'}, visuals_path=out)
        except Exception as e:  # noqa: BLE001
            check(f'{label}: xacro renders with cad_visuals true/false', False, repr(e))
            continue
        ok, detail = xml_wellformed(path_on)
        check(f'{label}: xacro renders with cad_visuals:=true, URDF well-formed', ok, detail)
        if not ok:
            continue
        on, off = Model(xml_on), Model(xml_off)
        bad = []
        for link, vname in (('turret_link', 'cad_0'), ('pitch_link', 'cad_1')):
            lv = on.links[link].findall('visual')
            names = [v.get('name') for v in lv]
            if names != [vname] or lv[0].find('geometry/mesh') is None:
                bad.append(f'{link}: visuals {names} expected [{vname}] (mesh)')
            if not off.links[link].findall('visual') or any(v.find('geometry/mesh') is not None
                                                            for v in off.links[link].findall('visual')):
                bad.append(f'{link}: cad_visuals:=false should give box/cylinder visuals only')
            n_on = len(on.links[link].findall('collision'))
            n_off = len(off.links[link].findall('collision'))
            if n_on != n_off or n_on == 0:
                bad.append(f'{link}: collisions {n_on} (true) vs {n_off} (false)')
        check(f'{label}: turret/pitch visuals are the CAD meshes, box visuals gone, collisions unchanged',
              not bad, '; '.join(bad))
        same = set(on.joints) == set(off.joints) and set(on.links) == set(off.links) and \
            len(on.plugins()) == len(off.plugins())
        check(f'{label}: joints, links and plugins identical with and without CAD visuals', same)
        wheel_vis = all(on.links[f'{m}_wheel_link'].find('visual/geometry/mesh') is not None for m in MODULES
                        if f'{m}_wheel_link' in on.links)
        check(f'{label}: wheel mesh visuals untouched', wheel_vis)
    # the committed file (stub or generated) must render too
    try:
        xml_c, _ = render_urdf({'cad_visuals': 'true'})
        mc = Model(xml_c)
        boxes = [v for l in ('turret_link', 'pitch_link') for v in mc.links[l].findall('visual')
                 if v.find('geometry/mesh') is None]
        check('cad: committed urdf/sentry_visuals.xacro renders with cad_visuals:=true (no box visuals left)', not boxes,
              f'{len(boxes)} box visuals')
    except Exception as e:  # noqa: BLE001
        check('cad: committed urdf/sentry_visuals.xacro renders with cad_visuals:=true', False, repr(e))
    if default_model is not None:
        auto_boxes = [v for l in ('turret_link', 'pitch_link') for v in default_model.links[l].findall('visual')]
        check('cad: default render (cad_visuals=auto, unresolved) falls back to the box visuals', len(auto_boxes) > 0)


def check_gz_sdf(urdf_path, worlds):
    gz = shutil.which('gz')
    if not gz:
        print('       (gz not on PATH: skipping `gz sdf -p` checks)')
        return
    for f in [urdf_path] + list(worlds):
        r = subprocess.run([gz, 'sdf', '-p', f], capture_output=True, text=True)
        err = (r.stderr.strip().splitlines() or [''])[-1]
        check(f'gz sdf -p {os.path.basename(f)}', r.returncode == 0, err if r.returncode else '')


# ----------------------------------------------------------------------------- main
def main():
    global VERBOSE
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--verbose', '-v', action='store_true')
    args = ap.parse_args()
    VERBOSE = args.verbose

    print(f'sentry_sim model check   package root: {PKG}')
    bridge_path = os.path.join(PKG, 'config', 'gazebo_bridge.yaml')
    try:
        bridge = load_yaml_list(bridge_path)
        check('gazebo_bridge.yaml: loads as a list of topic entries', isinstance(bridge, list) and bridge, f'{len(bridge)} entries')
    except Exception as e:  # noqa: BLE001
        check('gazebo_bridge.yaml: loads as a list of topic entries', False, repr(e))
        bridge = []
    if bridge:
        check_bridge_static(bridge)

    renders = [('default', {}, True, False),
               ('with_odin1=false', {'with_odin1': 'false'}, False, False),
               ('with_camera=true', {'with_camera': 'true'}, True, True)]
    default_urdf_path = None
    default_model = None
    for label, mapping, with_odin1, with_camera in renders:
        try:
            xml, path = render_urdf(mapping)
            check(f'{label}: xacro renders', True, path)
        except Exception as e:  # noqa: BLE001
            check(f'{label}: xacro renders', False, repr(e))
            continue
        ok, detail = xml_wellformed(path)
        check(f'{label}: URDF XML well-formed', ok, detail)
        if not ok:
            continue
        model = Model(xml)
        if label == 'default':
            default_urdf_path, default_model = path, model
        check_structure(model, label, with_odin1, with_camera)
        check_inertials(model, label)
        plugins = check_plugins(model, label)
        sensors = model.sensors()
        if with_odin1:
            sensors = check_sensors(model, label, bridge, with_camera)
        else:
            check(f'{label}: no lidar/imu sensors without the Odin1',
                  not [s for _, s in sensors if s.get('type') in ('gpu_lidar', 'imu')])
        check_bridge_coverage(model, label, bridge, plugins, sensors)

    # v0.4 drivetrains (xacro arg `drive`): WARN + skip when the xacro does not have the arg yet
    for drive in FIXED_DRIVES:
        label = f'drive={drive}'
        try:
            xml, path = render_urdf({'drive': drive})
        except Exception as e:  # noqa: BLE001
            warn(f'{label}: xacro renders', f'skipped (no `drive` xacro arg yet?): {e!r}')
            continue
        ok, detail = xml_wellformed(path)
        check(f'{label}: URDF XML well-formed', ok, detail)
        if not ok:
            continue
        model = Model(xml)
        if default_model is not None and set(model.joints) == set(default_model.joints):
            warn(f'{label}: xacro `drive` arg has no effect (joints identical to swerve); skipping {drive} checks')
            continue
        check(f'{label}: xacro renders', True, path)
        # check_structure expects the swerve joint set; run only the drive-independent parts here
        expected = ['base_footprint', 'turret_link', 'pitch_link', 'odin1_link', 'lidar', 'imu']
        missing = [l for l in expected if l not in model.links]
        check(f'{label}: chassis / turret / pitch / odin1 links exist', not missing,
              ('missing ' + ', '.join(missing)) if missing else '')
        check_fixed_drive(model, label, drive)
        check_inertials(model, label)
        plugins = model.plugins()
        jpc = [p for p in plugins if p.get('name') == 'gz::sim::systems::JointPositionController']
        check(f'{label}: pitch JointPositionController present', len(jpc) == 1
              and (jpc[0].findtext('joint_name') or '').strip() == 'pitch_joint', f'{len(jpc)} plugins')
        check(f'{label}: JointStatePublisher and OdometryPublisher present',
              any(p.get('name') == 'gz::sim::systems::JointStatePublisher' for p in plugins)
              and any(p.get('name') == 'gz::sim::systems::OdometryPublisher' for p in plugins))
        sensors = check_sensors(model, label, bridge, False)
        check_bridge_coverage(model, label, bridge, plugins, sensors)

    worlds = check_worlds()
    if default_model is not None:
        check_controller_joint_names(default_model)
    check_kinematics()
    check_fixed_kinematics()
    check_cad_visuals(default_model)
    if default_urdf_path:
        check_gz_sdf(default_urdf_path, worlds)

    n_fail = sum(1 for _, ok, _ in RESULTS if not ok)
    n = len(RESULTS)
    print('-' * 78)
    if n_fail:
        print(f'FAILED: {n_fail} of {n} checks failed')
        for name, ok, detail in RESULTS:
            if not ok:
                print(f'  - {name}' + (f': {detail}' if detail else ''))
        sys.exit(1)
    print(f'ALL {n} CHECKS PASSED')


if __name__ == '__main__':
    main()
