#!/usr/bin/env python3
"""Generate the procedural drivetrain visual meshes (binary STL, meters) into meshes/wheels/.

    python3 scripts/gen_wheel_meshes.py [--out DIR] [--preview PNG]

Files (all frames: mesh frame == URDF link frame, so the <visual> origin is identity):
  swerve_wheel.stl          tyre (chamfered torus-ish ring r 0.065, w 0.05) + hub disc + bolt heads. Axle = +Y.
  swerve_module.stl         steer bracket: single-sided fork plate on -Y down to the axle boss, top plate,
                            GM6020 steer motor cylinder (r 0.03, z 0.09..0.13) + shaft cap. Frame = steer link
                            (origin at the axle centre, z up). Clears the tyre (|y| <= 0.025, r <= 0.065).
  mecanum_wheel_left.stl    hub r 0.045 w 0.05 (axle Y) + 8 barrel rollers at 45 deg. "left" = roller sense used
  mecanum_wheel_right.stl   by fl/rr (free direction at the ground contact (1, 1, 0)/sqrt2 in the wheel frame);
                            "right" is its mirror (fr/rl, free direction (1,-1,0)/sqrt2). Outer radius 0.065.
  omni_wheel.stl            hub r 0.050 w 0.04 + 12 rollers with axes tangent to the rim (perpendicular to the
                            axle). Outer radius 0.065.

Collision geometry in the URDF stays a plain cylinder; these are visuals only. Meshes are concatenations of
primitives (no booleans), so they are not watertight where parts interpenetrate; that is fine for rendering.
"""
import argparse
import math
import os

import numpy as np
import trimesh
from trimesh.transformations import rotation_matrix, translation_matrix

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
OUT_DEFAULT = os.path.join(PKG, 'meshes', 'wheels')

WHEEL_R = 0.065          # outer radius of every wheel type
SEG = 48                 # segments for the big revolved parts
SEG_SMALL = 16           # segments for rollers / bolts

RX90 = rotation_matrix(math.pi / 2, [1, 0, 0])   # trimesh cylinders are along Z; this puts them along -Y/+Y


# --------------------------------------------------------------------------- helpers
def cyl_y(radius, length, center=(0, 0, 0), sections=SEG):
    """Cylinder with its axis along Y, centred at `center`."""
    m = trimesh.creation.cylinder(radius=radius, height=length, sections=sections)
    m.apply_transform(RX90)
    m.apply_translation(center)
    return m


def cyl_z(radius, length, center=(0, 0, 0), sections=SEG):
    m = trimesh.creation.cylinder(radius=radius, height=length, sections=sections)
    m.apply_translation(center)
    return m


def box(size, center=(0, 0, 0)):
    m = trimesh.creation.box(extents=size)
    m.apply_translation(center)
    return m


def revolve_y(profile_rz, sections=SEG):
    """Revolve a closed (r, z) profile about the Z axis, then rotate so the axis becomes +Y.
    profile_rz: list of (radius, axial) points, radius >= 0, ordered around the closed polygon."""
    pts = np.asarray(profile_rz, dtype=float)
    m = trimesh.creation.revolve(pts, sections=sections)
    m.apply_transform(RX90)
    return m


def tyre_profile(r_in, r_out, width, chamfer):
    """Rectangle in (r, axial) with the two outer corners chamfered (rounded-edge approximation)."""
    h = width / 2
    c = chamfer
    return [
        (r_in, -h),
        (r_out - c, -h),
        (r_out, -h + c),
        (r_out, h - c),
        (r_out - c, h),
        (r_in, h),
    ]


def barrel(radius, length, sections=SEG_SMALL, n_prof=5, bulge=0.75):
    """Barrel-shaped roller along Z: radius tapers toward the ends (mecanum roller look)."""
    h = length / 2
    prof = []
    ts = np.linspace(-h, h, n_prof)
    for t in ts:
        r = radius * (1.0 - (1.0 - bulge) * (t / h) ** 2)
        prof.append((r, t))
    # close the polygon along the axis
    pts = [(0.0, -h)] + prof + [(0.0, h)]
    m = trimesh.creation.revolve(np.asarray(pts), sections=sections)
    return m


def place_axis(mesh, axis, center):
    """Rotate a Z-axis-aligned mesh so its axis is `axis`, then move it to `center`."""
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(z, axis)
    s = np.linalg.norm(v)
    c = float(np.dot(z, axis))
    if s < 1e-9:
        if c < 0:
            mesh.apply_transform(rotation_matrix(math.pi, [1, 0, 0]))
    else:
        mesh.apply_transform(rotation_matrix(math.atan2(s, c), v))
    mesh.apply_translation(center)
    return mesh


def concat(parts):
    m = trimesh.util.concatenate(parts)
    m.merge_vertices()
    return m


# --------------------------------------------------------------------------- meshes
def swerve_wheel():
    r_hub = 0.042
    w = 0.05
    tyre = revolve_y(tyre_profile(r_hub - 0.002, WHEEL_R, w, 0.008))
    hub = cyl_y(r_hub, 0.028)
    cap = cyl_y(0.012, 0.036)                       # axle nut / hub cap
    bolts = []
    for k in range(6):
        a = 2 * math.pi * k / 6
        bolts.append(cyl_y(0.004, 0.032, center=(0.028 * math.cos(a), 0.0, 0.028 * math.sin(a)),
                           sections=8))
    # shallow groove pattern: 12 thin rings on the tread would blow up faces; keep a single centre groove
    groove = revolve_y([(WHEEL_R - 0.003, -0.002), (WHEEL_R + 0.0005, -0.002),
                        (WHEEL_R + 0.0005, 0.002), (WHEEL_R - 0.003, 0.002)])
    return concat([tyre, hub, cap, groove] + bolts)


def swerve_module():
    """Steer bracket in the steer-link frame: origin at the axle centre, z up, wheel axle along Y.
    Tyre occupies |y| <= 0.025, radius <= 0.065 around the origin: every part here stays at y <= -0.027
    or z >= 0.083, so nothing touches it."""
    plate_t = 0.008
    y_plate = -(0.025 + 0.002 + plate_t / 2)        # -0.031: 2 mm clearance from the tyre face
    parts = []
    # fork plate: from the axle up to the top plate
    parts.append(box((0.064, plate_t, 0.085), center=(0.0, y_plate, 0.085 / 2)))
    # axle bearing boss (round lower end of the plate) + axle stub on the outside of the plate
    parts.append(cyl_y(0.032, plate_t, center=(0.0, y_plate, 0.0)))
    parts.append(cyl_y(0.010, 0.006, center=(0.0, y_plate - plate_t / 2 - 0.003, 0.0), sections=SEG_SMALL))
    # drive motor (M3508) sits outboard on the fork plate
    parts.append(cyl_y(0.021, 0.030, center=(0.0, y_plate - plate_t / 2 - 0.015, 0.0), sections=32))
    # gusset ribs on the outside of the plate
    for x in (-0.026, 0.026):
        parts.append(box((0.006, 0.010, 0.050), center=(x, y_plate - plate_t / 2 - 0.005, 0.055)))
    # top plate spanning over the tyre
    parts.append(box((0.090, 0.080, 0.006), center=(0.0, 0.0, 0.086)))
    # GM6020 steer motor: r 0.03, z 0.09..0.13, with a shaft cap
    parts.append(cyl_z(0.030, 0.040, center=(0.0, 0.0, 0.110)))
    parts.append(cyl_z(0.034, 0.004, center=(0.0, 0.0, 0.091)))     # flange
    parts.append(cyl_z(0.012, 0.006, center=(0.0, 0.0, 0.133), sections=SEG_SMALL))
    # motor cable stub
    parts.append(box((0.012, 0.020, 0.008), center=(0.0, 0.036, 0.100)))
    return concat(parts)


def mecanum_wheel(sign):
    """sign=+1 ("left"): roller axis at the ground contact (0,0,-r) is (1, 1, 0)/sqrt2 in the wheel frame,
    sign=-1 ("right"): (1,-1,0)/sqrt2. Rotating that roller about the axle (Y) keeps the Y component."""
    w = 0.05
    hub_r = 0.045
    roll_r = 0.012
    roll_len = 0.045
    r_c = 0.053
    parts = [cyl_y(hub_r, w)]
    # hub side flanges + centre bore
    for y in (-w / 2 + 0.002, w / 2 - 0.002):
        parts.append(cyl_y(hub_r + 0.004, 0.004, center=(0.0, y, 0.0)))
    parts.append(cyl_y(0.010, w + 0.006, sections=SEG_SMALL))
    axis0 = np.array([1.0, sign * 1.0, 0.0]) / math.sqrt(2)
    n_roll = 8
    for k in range(n_roll):
        roller = barrel(roll_r, roll_len)
        place_axis(roller, axis0, (0.0, 0.0, -r_c))
        # roller pin: thin cylinder through the barrel, slightly longer
        pin = trimesh.creation.cylinder(radius=0.003, height=roll_len + 0.006, sections=8)
        place_axis(pin, axis0, (0.0, 0.0, -r_c))
        R = rotation_matrix(2 * math.pi * k / n_roll, [0, 1, 0])
        roller.apply_transform(R)
        pin.apply_transform(R)
        parts += [roller, pin]
    return concat(parts)


def omni_wheel():
    w = 0.04
    hub_r = 0.050
    roll_r = 0.008
    roll_len = 0.020
    r_c = WHEEL_R - roll_r      # 0.057 -> outer radius 0.065
    parts = [cyl_y(hub_r, w)]
    parts.append(cyl_y(0.010, w + 0.006, sections=SEG_SMALL))
    # two thin side plates that hold the roller pins
    for y in (-w / 2 + 0.0015, w / 2 - 0.0015):
        parts.append(cyl_y(hub_r + 0.004, 0.003, center=(0.0, y, 0.0)))
    n_roll = 12
    for k in range(n_roll):
        roller = trimesh.creation.cylinder(radius=roll_r, height=roll_len, sections=SEG_SMALL)
        # axis tangent to the rim: at the bottom point (0,0,-r_c) the tangent is +X
        place_axis(roller, (1.0, 0.0, 0.0), (0.0, 0.0, -r_c))
        # roller pin along the roller axis, held by two small lugs on the hub rim
        pin = trimesh.creation.cylinder(radius=0.0025, height=roll_len + 0.010, sections=8)
        place_axis(pin, (1.0, 0.0, 0.0), (0.0, 0.0, -r_c))
        lugs = [box((0.004, 0.012, 0.014), center=(sx * (roll_len / 2 + 0.003), 0.0, -r_c + 0.002))
                for sx in (-1, 1)]
        R = rotation_matrix(2 * math.pi * k / n_roll, [0, 1, 0])
        for lug in lugs:
            lug.apply_transform(R)
        parts += lugs
        R = rotation_matrix(2 * math.pi * k / n_roll, [0, 1, 0])
        roller.apply_transform(R)
        pin.apply_transform(R)
        parts += [roller, pin]
    return concat(parts)


BUILDERS = {
    'swerve_wheel.stl': swerve_wheel,
    'swerve_module.stl': swerve_module,
    'mecanum_wheel_left.stl': lambda: mecanum_wheel(+1),
    'mecanum_wheel_right.stl': lambda: mecanum_wheel(-1),
    'omni_wheel.stl': omni_wheel,
}


# --------------------------------------------------------------------------- preview
def preview(meshes, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection

    views = [('front (X-Z, looking along -Y... axle into page)', 0, 2, 1),
             ('side (Y-Z, axle horizontal)', 1, 2, 0),
             ('top (X-Y)', 0, 1, 2)]
    fig, axes = plt.subplots(len(meshes), len(views), figsize=(4 * len(views), 3.6 * len(meshes)))
    axes = np.atleast_2d(axes)
    for i, (name, m) in enumerate(meshes.items()):
        tri = m.vertices[m.faces]
        for j, (title, a, b, depth) in enumerate(views):
            ax = axes[i, j]
            order = np.argsort(tri[:, :, depth].mean(axis=1))      # painter's algorithm
            polys = tri[order][:, :, [a, b]]
            # simple shading from the face normal component toward the viewer
            nrm = m.face_normals[order][:, depth]
            shade = 0.35 + 0.6 * np.clip(np.abs(nrm), 0, 1)
            colors = np.stack([shade * 0.8, shade * 0.85, shade * 0.95, np.ones_like(shade)], axis=1)
            pc = PolyCollection(polys, facecolors=colors, edgecolors='none')
            ax.add_collection(pc)
            ax.set_aspect('equal')
            ax.set_xlim(-0.09, 0.09)
            lo, hi = (-0.09, 0.15) if 'module' in name else (-0.09, 0.09)
            ax.set_ylim(lo, hi)
            ax.grid(True, lw=0.3)
            ax.set_title(f'{name}\n{title}', fontsize=8)
            ax.set_xlabel('xyz'[a], fontsize=7)
            ax.set_ylabel('xyz'[b], fontsize=7)
            ax.tick_params(labelsize=6)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f'preview written to {path}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=OUT_DEFAULT)
    ap.add_argument('--preview', default=None, help='write a matplotlib 3-view PNG of every mesh here')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    meshes = {}
    for fname, build in BUILDERS.items():
        m = build()
        path = os.path.join(args.out, fname)
        m.export(path, file_type='stl')          # binary STL
        meshes[fname] = m
        ext = m.bounds
        print(f'{fname:26s} {os.path.getsize(path)/1024:7.1f} KB  faces={len(m.faces):5d}  '
              f'watertight={m.is_watertight}  bounds x[{ext[0][0]:+.3f},{ext[1][0]:+.3f}] '
              f'y[{ext[0][1]:+.3f},{ext[1][1]:+.3f}] z[{ext[0][2]:+.3f},{ext[1][2]:+.3f}]')
    if args.preview:
        preview(meshes, args.preview)


if __name__ == '__main__':
    main()
