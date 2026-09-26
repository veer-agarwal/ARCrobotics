#!/usr/bin/env python3
"""Generate urdf/sentry_visuals.xacro from the CAD mesh manifest (meshes/cad/manifest.json).

    gen_visuals.py [--manifest PATH] [--out PATH] [--check] [--selftest]

The manifest is written by the Onshape export and unpacked by scripts/import_cad_meshes.py:

    {"units": "m",
     "frames": {"cad_to_robot_translation": [tx, ty, tz], "pitch_link_origin_robot": [0, 0, 0.482]},
     "occurrences": [{"name": "<part name> <n>", "link": "turret_link" | "pitch_link",
                      "file": "parts/pNNN.glb" (or .stl), "transform": [16 row-major numbers, part -> CAD assembly],
                      "bbox_cad": [[lo], [hi]]}, ...]}

Frame math (no rotation between the CAD assembly frame and the robot frame):
    robot = cad + cad_to_robot_translation
    visual xyz (in the link frame) = T[0:3, 3] + cad_to_robot_translation - link_origin_robot
    visual rpy = fixed-axis roll/pitch/yaw of T[0:3, 0:3]   (URDF: R = Rz(yaw) * Ry(pitch) * Rx(roll))
where link_origin_robot is (0, 0, 0) for turret_link (the robot origin) and frames.pitch_link_origin_robot
for pitch_link (the pitch axis, identity rotation at pitch = 0).

The output is a <robot> holding two xacro macros, cad_visuals_turret and cad_visuals_pitch, one <visual>
per occurrence. Macros, not links: URDF visuals must sit INSIDE the <link> element, so sentry.urdf.xacro
calls the macro from within turret_link / pitch_link when its `cad_visuals` arg is true. Mesh paths use the
`mesh_dir` property of sentry.urdf.xacro (package://sentry_sim/meshes).

Without a manifest a stub with two empty macros is written so the include in sentry.urdf.xacro stays valid.

--check only validates the manifest and prints the per-link bounding box in the ROBOT frame
(sanity: turret roughly x,y -0.3..0.3, z 0..0.6; pitch parts around z 0.44..0.55).
--selftest runs the rpy <-> matrix round-trip test and exits.
"""
import argparse
import json
import math
import os
import random
import sys
import unicodedata

def _pkg_root():
    """Package root: the source tree (scripts/..), or share/sentry_sim when run from the install space
    (lib/sentry_sim/<script> -> <prefix>/share/sentry_sim), so meshes/ and urdf/ resolve in both."""
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.dirname(here)
    if os.path.isdir(os.path.join(src, 'urdf')):
        return src
    share = os.path.join(os.path.dirname(src), 'share', 'sentry_sim')
    return share if os.path.isdir(os.path.join(share, 'urdf')) else src


PKG = _pkg_root()
DEFAULT_MANIFEST = os.path.join(PKG, 'meshes', 'cad', 'manifest.json')
DEFAULT_OUT = os.path.join(PKG, 'urdf', 'sentry_visuals.xacro')

LINKS = ('turret_link', 'pitch_link')
MACRO_OF = {'turret_link': 'cad_visuals_turret', 'pitch_link': 'cad_visuals_pitch'}
DEFAULT_PITCH_ORIGIN = [0.0, 0.0, 0.482]
CAD_RGBA = '0.72 0.72 0.75 1'


# ----------------------------------------------------------------------------- rotation helpers
def rpy_to_mat(r, p, y):
    """URDF fixed-axis convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def mat_to_rpy(R, eps=1e-9):
    """Inverse of rpy_to_mat with the gimbal-lock guard (|cos(pitch)| ~ 0 -> yaw := 0, roll absorbs it)."""
    sp = -R[2][0]
    sp = max(-1.0, min(1.0, sp))
    cp = math.sqrt(R[0][0] ** 2 + R[1][0] ** 2)
    pitch = math.atan2(sp, cp)
    if cp > eps:
        roll = math.atan2(R[2][1], R[2][2])
        yaw = math.atan2(R[1][0], R[0][0])
    else:
        yaw = 0.0
        # pitch = +pi/2: R01 = sin(r - y), R02 = cos(r - y);  pitch = -pi/2: R01 = -sin(r + y), R02 = -cos(r + y)
        roll = math.atan2(R[0][1], R[0][2]) if sp > 0 else math.atan2(-R[0][1], -R[0][2])
    return roll, pitch, yaw


def mat_diff(a, b):
    return max(abs(a[i][j] - b[i][j]) for i in range(3) for j in range(3))


def self_test(n=500, seed=3):
    """Random rpy -> matrix -> rpy -> matrix round trip; returns the worst matrix error (must be < 1e-9)."""
    rng = random.Random(seed)
    worst = 0.0
    cases = [(rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi / 2, math.pi / 2), rng.uniform(-math.pi, math.pi))
             for _ in range(n)]
    # exact gimbal-lock cases
    cases += [(0.3, math.pi / 2, 0.7), (-1.1, -math.pi / 2, 0.4), (0.0, math.pi / 2, 0.0), (2.0, -math.pi / 2, -2.5)]
    for rpy in cases:
        R = rpy_to_mat(*rpy)
        R2 = rpy_to_mat(*mat_to_rpy(R))
        worst = max(worst, mat_diff(R, R2))
    return worst


# ----------------------------------------------------------------------------- manifest
def load_manifest(path):
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def validate_manifest(man):
    """Return a list of problems (empty = ok)."""
    bad = []
    if not isinstance(man, dict):
        return ['manifest is not a JSON object']
    if str(man.get('units', 'm')).lower() not in ('m', 'meter', 'meters', 'metre', 'metres'):
        bad.append(f"units = {man.get('units')!r}, expected metres")
    frames = man.get('frames') or {}
    t = frames.get('cad_to_robot_translation')
    if not (isinstance(t, list) and len(t) == 3):
        bad.append('frames.cad_to_robot_translation missing or not 3 numbers')
    occs = man.get('occurrences')
    if not isinstance(occs, list) or not occs:
        bad.append('occurrences missing or empty')
        return bad
    for i, o in enumerate(occs):
        tag = f'occurrence {i} ({o.get("name", "?")!r})' if isinstance(o, dict) else f'occurrence {i}'
        if not isinstance(o, dict):
            bad.append(tag + ': not an object')
            continue
        if o.get('link') not in LINKS:
            bad.append(f'{tag}: link {o.get("link")!r} not in {LINKS}')
        if not isinstance(o.get('file'), str) or not o['file']:
            bad.append(tag + ': file missing')
        T = o.get('transform')
        if not (isinstance(T, list) and len(T) == 16):
            bad.append(tag + ': transform is not 16 numbers')
        else:
            try:
                R = [[float(T[4 * r + c]) for c in range(3)] for r in range(3)]
            except (TypeError, ValueError):
                bad.append(tag + ': transform not numeric')
                continue
            det = (R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1])
                   - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
                   + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]))
            if abs(det - 1.0) > 1e-3:
                bad.append(f'{tag}: rotation part not a proper rotation (det = {det:.4f}; scaled or mirrored?)')
            if any(abs(float(T[12 + k])) > 1e-6 for k in range(3)) or abs(float(T[15]) - 1.0) > 1e-6:
                bad.append(f'{tag}: last row is not [0 0 0 1] (not row-major?)')
    return bad


def occurrence_pose(occ, frames):
    """(xyz, rpy) of the occurrence's visual in its link frame."""
    T = [float(v) for v in occ['transform']]
    R = [[T[4 * r + c] for c in range(3)] for r in range(3)]
    t = [T[3], T[7], T[11]]
    c2r = [float(v) for v in frames.get('cad_to_robot_translation', [0.0, 0.0, 0.0])]
    origin = [0.0, 0.0, 0.0]
    if occ['link'] == 'pitch_link':
        origin = [float(v) for v in frames.get('pitch_link_origin_robot', DEFAULT_PITCH_ORIGIN)]
    xyz = [t[k] + c2r[k] - origin[k] for k in range(3)]
    return xyz, list(mat_to_rpy(R))


def robot_bbox(occ, frames):
    """Occurrence bbox_cad shifted into the robot frame, or None if absent."""
    bb = occ.get('bbox_cad')
    if not (isinstance(bb, list) and len(bb) == 2):
        return None
    c2r = [float(v) for v in frames.get('cad_to_robot_translation', [0.0, 0.0, 0.0])]
    lo = [float(bb[0][k]) + c2r[k] for k in range(3)]
    hi = [float(bb[1][k]) + c2r[k] for k in range(3)]
    return lo, hi


# ----------------------------------------------------------------------------- output
def fmt(v):
    s = f'{v:.6f}'
    if s in ('-0.000000',):
        s = '0.000000'
    return s


def ascii_name(name):
    """ASCII-only version of a part name (non-ASCII runs -> '_')."""
    out = []
    for ch in unicodedata.normalize('NFKD', str(name)):
        out.append(ch if 32 <= ord(ch) < 127 else '_')
    s = ''.join(out)
    while '__' in s:
        s = s.replace('__', '_')
    return s.strip('_ ') or 'part'


def comment_safe(text):
    """XML comments must not contain '--' and cannot end with '-'."""
    text = str(text).replace('--', '- -')
    while text.endswith('-'):
        text = text[:-1] + ' '
    return text


def header(note):
    return ('<?xml version="1.0" encoding="utf-8"?>\n'
            '<!--\n'
            '  GENERATED by scripts/gen_visuals.py. Do not edit; rerun the script (import_cad_meshes.py runs it).\n'
            f'  {comment_safe(note)}\n'
            '  Macros are expanded INSIDE turret_link / pitch_link by sentry.urdf.xacro when cad_visuals is true.\n'
            '  Mesh paths use the mesh_dir property of sentry.urdf.xacro (package://sentry_sim/meshes).\n'
            '-->\n'
            '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">\n')


def write_stub(out):
    text = header('No meshes/cad/manifest.json was found: empty macros (box visuals are used).')
    for link in LINKS:
        text += f'  <xacro:macro name="{MACRO_OF[link]}">\n  </xacro:macro>\n'
    text += '</robot>\n'
    with open(out, 'w', encoding='utf-8') as f:
        f.write(text)


def write_visuals(man, out):
    frames = man.get('frames') or {}
    occs = man['occurrences']
    counts = {link: 0 for link in LINKS}
    per_link = {link: [] for link in LINKS}
    skipped = 0
    for i, occ in enumerate(occs):
        if occ.get('link') not in LINKS:
            skipped += 1
            continue
        xyz, rpy = occurrence_pose(occ, frames)
        per_link[occ['link']].append((i, occ, xyz, rpy))
    src = man.get('source', '?')
    note = f'Source: {src}; exported {man.get("exported", "?")}; {len(occs)} occurrences.'
    text = header(note)
    for link in LINKS:
        text += f'\n  <!-- {link}: {len(per_link[link])} CAD parts -->\n'
        text += f'  <xacro:macro name="{MACRO_OF[link]}">\n'
        for i, occ, xyz, rpy in per_link[link]:
            name = occ.get('name', f'part {i}')
            text += (f'    <!-- cad_{i}: {comment_safe(name)} (ascii: {comment_safe(ascii_name(name))}) '
                     f'file {comment_safe(occ["file"])} -->\n')
            text += (f'    <visual name="cad_{i}">\n'
                     f'      <origin xyz="{fmt(xyz[0])} {fmt(xyz[1])} {fmt(xyz[2])}" '
                     f'rpy="{fmt(rpy[0])} {fmt(rpy[1])} {fmt(rpy[2])}"/>\n'
                     f'      <geometry><mesh filename="${{mesh_dir}}/cad/{occ["file"]}"/></geometry>\n'
                     f'      <material name="cad_grey"><color rgba="{CAD_RGBA}"/></material>\n'
                     f'    </visual>\n')
            counts[link] += 1
        text += '  </xacro:macro>\n'
    text += '</robot>\n'
    with open(out, 'w', encoding='utf-8') as f:
        f.write(text)
    return counts, skipped


def print_check(man, manifest_path):
    problems = validate_manifest(man)
    frames = man.get('frames') or {}
    occs = man.get('occurrences') or []
    print(f'manifest: {manifest_path}')
    print(f'  source: {man.get("source", "?")}  exported: {man.get("exported", "?")}  units: {man.get("units", "?")}')
    print(f'  cad_to_robot_translation: {frames.get("cad_to_robot_translation")}  '
          f'pitch_link_origin_robot: {frames.get("pitch_link_origin_robot", DEFAULT_PITCH_ORIGIN)}')
    files = {o.get('file') for o in occs if isinstance(o, dict)}
    print(f'  occurrences: {len(occs)}  distinct files: {len(files)}')
    mesh_dir = os.path.dirname(os.path.abspath(manifest_path))
    missing = sorted(f for f in files if isinstance(f, str) and not os.path.isfile(os.path.join(mesh_dir, f)))
    if missing:
        print(f'  WARNING: {len(missing)} referenced mesh files missing under {mesh_dir} (first: {missing[:3]})')
    for link in LINKS:
        sel = [o for o in occs if isinstance(o, dict) and o.get('link') == link]
        lo = [math.inf] * 3
        hi = [-math.inf] * 3
        n_bb = 0
        for o in sel:
            bb = robot_bbox(o, frames)
            if bb is None:
                continue
            n_bb += 1
            lo = [min(a, b) for a, b in zip(lo, bb[0])]
            hi = [max(a, b) for a, b in zip(hi, bb[1])]
        if n_bb:
            print(f'  {link}: {len(sel)} parts, bbox in ROBOT frame  '
                  f'x {lo[0]:+.3f}..{hi[0]:+.3f}  y {lo[1]:+.3f}..{hi[1]:+.3f}  z {lo[2]:+.3f}..{hi[2]:+.3f}')
        else:
            print(f'  {link}: {len(sel)} parts, no bbox_cad data')
    print('  expected roughly: turret x,y -0.3..0.3 z 0..0.6 ; pitch parts z 0.44..0.55 (robot frame)')
    if problems:
        print(f'  {len(problems)} problem(s):')
        for p in problems[:20]:
            print('   - ' + p)
    else:
        print('  manifest OK')
    return not problems


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--manifest', default=DEFAULT_MANIFEST, help=f'manifest path (default {DEFAULT_MANIFEST})')
    ap.add_argument('--out', default=DEFAULT_OUT, help=f'output xacro (default {DEFAULT_OUT})')
    ap.add_argument('--check', action='store_true', help='validate the manifest and print robot-frame bboxes only')
    ap.add_argument('--selftest', action='store_true', help='rpy round-trip self test only')
    args = ap.parse_args(argv)

    worst = self_test()
    if args.selftest:
        print(f'rpy round trip worst matrix error {worst:.2e}')
        return 0 if worst < 1e-9 else 1
    if worst >= 1e-9:
        sys.exit(f'gen_visuals.py: rpy self test failed (worst error {worst:.2e})')

    if not os.path.isfile(args.manifest):
        if args.check:
            print(f'gen_visuals.py: no manifest at {args.manifest}')
            return 1
        write_stub(args.out)
        print(f'gen_visuals.py: no manifest at {args.manifest}; wrote stub {args.out} (empty macros).')
        print('  hint: python3 scripts/import_cad_meshes.py [--to-stl] to unpack the Onshape export first.')
        return 0

    man = load_manifest(args.manifest)
    if args.check:
        return 0 if print_check(man, args.manifest) else 1

    problems = validate_manifest(man)
    if problems:
        print(f'gen_visuals.py: manifest {args.manifest} has {len(problems)} problem(s):')
        for p in problems[:20]:
            print('   - ' + p)
        sys.exit(1)
    counts, skipped = write_visuals(man, args.out)
    print(f'gen_visuals.py: wrote {args.out}')
    for link in LINKS:
        print(f'  {link}: {counts[link]} visuals')
    if skipped:
        print(f'  skipped {skipped} occurrence(s) with an unknown link')
    return 0


if __name__ == '__main__':
    sys.exit(main())
