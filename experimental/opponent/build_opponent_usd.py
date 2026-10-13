"""Build the simplified opponent robot as a USD stage of primitive cubes.

Run with Isaac Sim's bundled Python:

    scripts/usd_python.sh experimental/opponent/build_opponent_usd.py

Writes isaac_sim/assets/opponent/opponent.usd.

Why this is built rather than imported:
`TR-Simulation-ARCTIC-2026/.../resource/models/infantry/infantry.urdf` is the
only opponent CAD in the repository and it is not usable in PhysX as it
stands. It is a SolidWorks Y-up export: `yaw_joint` turns about `0 1 0`,
`pitch_joint` about `1 0 0`, and the root is prismatic-Z plus prismatic-X plus
revolute-Y. Its only collider is a 2 mm thick disc
(`<cylinder radius="0.28" length="0.002"/>`), four links carry mass 0 with an
all-zero inertia tensor, `plates_link` is 68,768 triangles with its collision
commented out, and the mesh paths use a `package://infantry` name that does
not resolve. Converting it is its own task.

So the prototype uses the shape the auto-aim simulation already treats as the
opponent: a chassis box carrying one armor plate. Both come from committed
geometry.

    chassis   target_model.CHASSIS_SIZE            0.40 x 0.40 x 0.15
    plate     sentry_sim/models/armor_plate/model.sdf

The plate keeps collisions here. `target_model.prepare_plate_model` strips
every `<collision>` because the auto-aim target must not touch the arena or
the Sentry; this prototype wants contact, so that strip is not copied.

The opponent is one rigid body driven kinematically by the scripted
trajectory. It does not have wheels or a drivetrain.
"""
import argparse
import math
import os
import re
import xml.etree.ElementTree as ET

import sys

sys.path.insert(0, os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..')))
from arc_isaac import paths, rotation  # noqa: E402

from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402

# --- geometry read out of the Gazebo packages ---------------------------------




def chassis_size():
    """target_model.CHASSIS_SIZE, read from the source rather than copied."""
    path = paths.source('target_model')
    with open(path, encoding='utf-8') as f:
        text = f.read()
    match = re.search(
        r'^CHASSIS_SIZE\s*=\s*\(([^)]*)\)', text, re.M)
    if not match:
        raise ValueError(f'CHASSIS_SIZE not found in {path}')
    return tuple(float(v) for v in match.group(1).split(','))


def plate_boxes():
    """Every visual box of the armor plate, in the plate's own frame.

    Returns [(name, (x, y, z), (sx, sy, sz))]. The plate frame is the
    CV_Detection convention: origin at the centre of the front face,
    +x right, +y DOWN, +z into the robot.
    """
    path = paths.source('armor_plate')
    link = ET.parse(path).getroot().find('.//model/link')
    out = []
    for visual in link.findall('visual'):
        size = visual.findtext('geometry/box/size')
        if size is None:
            continue
        pose = visual.findtext('pose', '0 0 0 0 0 0').split()
        out.append((
            visual.get('name', '').removesuffix('_v'),
            tuple(float(v) for v in pose[0:3]),
            tuple(float(v) for v in size.split())))
    if not out:
        raise ValueError(f'no box visuals in {path}')
    return out


# --- build --------------------------------------------------------------------

CHASSIS_COLOR = (0.35, 0.37, 0.42)
# Enemy light-bar colour. The Sentry is Red in the prototype, so the opponent
# is Blue. target_model.BAR_COLORS['blue'] is '0 0.4 1'.
BAR_COLOR = (0.0, 0.4, 1.0)
PLATE_BODY_COLOR = (0.08, 0.08, 0.09)
STICKER_COLOR = (0.95, 0.95, 0.95)
GLYPH_COLOR = (0.02, 0.02, 0.02)

COLORS = {
    'plate_body': PLATE_BODY_COLOR,
    'bar_left': BAR_COLOR,
    'bar_right': BAR_COLOR,
    'sticker': STICKER_COLOR,
    'sticker_glyph': GLYPH_COLOR,
}

# Mass of the whole opponent. The auto-aim plate is 0.15 kg; a real infantry
# is roughly 15 to 20 kg. The opponent is driven kinematically, so this only
# affects how the Sentry bounces off it.
OPPONENT_MASS = 18.0

ROOT = '/opponent'
# Plate front face sits proud of the chassis face, as in target_model.
PLATE_PROUD_M = 0.012
# The plate's +y is DOWN and its +z points INTO the robot. To mount it facing
# chassis +x: roll -90 degrees, then yaw (direction of +z) - 90 degrees. With
# +z pointing along chassis -x, that is yaw = pi - pi/2 = pi/2.
# This matches target_model.MOUNT_RPY exactly.
MOUNT_RPY = (-math.pi / 2.0, 0.0, math.pi / 2.0)


def _quat_from_rpy(roll, pitch, yaw):
    """Fixed-axis RPY as a Gf quaternion. See arc_isaac/rotation.py for why this
    does not compose Gf.Rotation objects."""
    return Gf.Quatf(*rotation.rpy_to_quat(roll, pitch, yaw))


def _cube(stage, path, centre, size, color, collide):
    xform = UsdGeom.Xform.Define(stage, path)
    xform.AddTranslateOp().Set(Gf.Vec3d(*centre))
    cube = UsdGeom.Cube.Define(stage, f'{path}/geom')
    cube.GetSizeAttr().Set(2.0)
    UsdGeom.Xformable(cube).AddScaleOp().Set(
        Gf.Vec3f(*[s / 2.0 for s in size]))
    cube.GetDisplayColorAttr().Set([Gf.Vec3f(*color)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def build(out_path):
    size = chassis_size()
    plate = plate_boxes()

    stage = Usd.Stage.CreateNew(out_path)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)

    # The opponent is the root and the default prim; see build_arena_usd.py.
    # One rigid body for the whole opponent. The trajectory writes its pose
    # every step, so it is kinematic: PhysX moves it without letting contacts
    # push it around.
    body = UsdGeom.Xform.Define(stage, ROOT)
    stage.SetDefaultPrim(body.GetPrim())
    rigid = UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    rigid.CreateKinematicEnabledAttr().Set(True)
    mass_api = UsdPhysics.MassAPI.Apply(body.GetPrim())
    mass_api.CreateMassAttr().Set(OPPONENT_MASS)

    # Chassis box, centred so its underside sits on z = 0 of the body frame.
    _cube(stage, f'{ROOT}/chassis',
          (0.0, 0.0, size[2] / 2.0), size, CHASSIS_COLOR, collide=True)

    # Armor plate. The plate frame's origin is the centre of its front face.
    plate_origin = (size[0] / 2.0 + PLATE_PROUD_M, 0.0, size[2] / 2.0)
    plate_xform = UsdGeom.Xform.Define(stage, f'{ROOT}/armor_plate')
    plate_xform.AddTranslateOp().Set(Gf.Vec3d(*plate_origin))
    plate_xform.AddOrientOp().Set(_quat_from_rpy(*MOUNT_RPY))

    for name, centre, box_size in plate:
        # Only the plate body collides. The light bars, sticker and glyph are
        # 0.5 to 2 mm thick decals; colliders that thin jitter in PhysX and
        # add nothing, since the plate body already fills the same footprint.
        _cube(stage, f'{ROOT}/armor_plate/{name}',
              centre, box_size, COLORS.get(name, (0.5, 0.5, 0.5)),
              collide=(name == 'plate_body'))

    stage.GetRootLayer().Save()
    return size, plate


def main():
    default_out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               'opponent.usda')
    parser = argparse.ArgumentParser(
        description='Build the simplified opponent USD.')
    parser.add_argument('--out', default=default_out)
    args = parser.parse_args()

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    if os.path.exists(args.out):
        os.remove(args.out)
    size, plate = build(args.out)
    print(f'wrote {args.out}')
    print(f'chassis {size}, {len(plate)} plate boxes '
          f'({sum(1 for n, _, _ in plate if n == "plate_body")} colliding)')


if __name__ == '__main__':
    main()
