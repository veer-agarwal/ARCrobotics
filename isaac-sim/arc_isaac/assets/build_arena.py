"""Build the 2026 arena as a USD stage of primitive cubes.

Run with Isaac Sim's bundled Python:

    scripts/usd_python.sh -m arc_isaac.assets.build_arena
    scripts/usd_python.sh -m arc_isaac.assets.build_arena --subset red_half

Writes assets/arena/arc_arena_2026.usda.

This needs only `pxr`, not a running simulator, so it does not start
SimulationApp.

Why cubes and not the CAD meshes: arc_arena.sdf is already 100 percent boxes
built from the Onshape CAD, so converting it gives exact collision with no
convex decomposition and an instant load. The glTF field in
TR-Simulation-ARCTIC-2026 stays available as an optional visual skin later;
see CONVENTIONS.md for its 90 degree frame difference.

Each box becomes an Xform holding a Cube. A unit Cube spans -1..1, so the
scale is size/2. The field is static: CollisionAPI with no RigidBodyAPI, which
PhysX treats as immovable geometry. Cube is an analytic shape, so PhysX uses a
true box collider and no approximation attribute is needed.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..')))
from arc_isaac import paths, rotation  # noqa: E402
from arc_isaac.sources import field_geometry  # noqa: E402

from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

# Visual grouping only. Colour carries no physics meaning; it makes the field
# readable in the viewport and in camera frames.
COLORS = {
    'floor': (0.78, 0.82, 0.86),
    'perim': (0.55, 0.55, 0.58),
    'long': (0.30, 0.40, 0.75),
    'short': (0.30, 0.40, 0.75),
    'centre': (0.60, 0.60, 0.62),
    'deck': (0.58, 0.58, 0.60),
    'ramp': (0.90, 0.60, 0.10),
}
DEFAULT_COLOR = (0.70, 0.70, 0.70)

# The Gazebo world gives the ground plane mu 1.0 and sentry_dims.xacro gives
# the tyre wheel_mu 1.0, so 1.0 on both sides keeps the simulators comparable.
FIELD_STATIC_FRICTION = 1.0
FIELD_DYNAMIC_FRICTION = 1.0
FIELD_RESTITUTION = 0.0

FIELD_PATH = '/arc_field'
MATERIAL_PATH = f'{FIELD_PATH}/FieldPhysicsMaterial'


def _color_for(name):
    for prefix, rgb in COLORS.items():
        if name.startswith(prefix):
            return rgb
    return DEFAULT_COLOR


def _quat_from_rpy(roll, pitch, yaw):
    """Fixed-axis RPY as a Gf quaternion. See arc_isaac/rotation.py for why this
    does not compose Gf.Rotation objects."""
    return Gf.Quatf(*rotation.rpy_to_quat(roll, pitch, yaw))


def _field_material(stage):
    """One physics material for every field surface."""
    material = UsdShade.Material.Define(stage, MATERIAL_PATH)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr().Set(FIELD_STATIC_FRICTION)
    api.CreateDynamicFrictionAttr().Set(FIELD_DYNAMIC_FRICTION)
    api.CreateRestitutionAttr().Set(FIELD_RESTITUTION)
    return material


def build(out_path, subset='full', world_path=None):
    boxes = field_geometry.structural_boxes(world_path, subset=subset)

    stage = Usd.Stage.CreateNew(out_path)
    # CONVENTIONS.md: metres and Z up, set explicitly. Isaac defaults a new
    # stage to centimetres.
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)

    # The field itself is the root and the default prim, so
    # add_reference_to_stage(path, '/World/arc_field') maps it there with no
    # extra nesting. A '/World' wrapper inside an asset would arrive as
    # /World/arc_field/arc_field.
    field = UsdGeom.Xform.Define(stage, FIELD_PATH)
    stage.SetDefaultPrim(field.GetPrim())
    material = _field_material(stage)

    for box in boxes:
        xform = UsdGeom.Xform.Define(stage, f'{FIELD_PATH}/{box.name}')
        xform.AddTranslateOp().Set(Gf.Vec3d(*box.pos))
        if box.is_rotated:
            xform.AddOrientOp().Set(_quat_from_rpy(*box.rpy))

        cube = UsdGeom.Cube.Define(stage, f'{FIELD_PATH}/{box.name}/geom')
        cube.GetSizeAttr().Set(2.0)
        UsdGeom.Xformable(cube).AddScaleOp().Set(
            Gf.Vec3f(*[s / 2.0 for s in box.size]))
        cube.GetDisplayColorAttr().Set([Gf.Vec3f(*_color_for(box.name))])

        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        binding = UsdShade.MaterialBindingAPI.Apply(cube.GetPrim())
        binding.Bind(material, UsdShade.Tokens.weakerThanDescendants,
                     'physics')

    stage.GetRootLayer().Save()
    return boxes


def main():
    parser = argparse.ArgumentParser(
        description='Build the 2026 arena USD from arc_arena.sdf.')
    parser.add_argument('--subset', default='full',
                        choices=('full', 'red_half'))
    # Each subset gets its own file. arc_isaac/scene.py picks the file from
    # its --subset, so one shared name would make the two disagree silently.
    parser.add_argument('--out', default=None)
    parser.add_argument('--world', default=None,
                        help='override the arc_arena.sdf path')
    args = parser.parse_args()
    if args.out is None:
        name = ('arc_arena_2026.usda' if args.subset == 'full'
                else f'arc_arena_2026_{args.subset}.usda')
        args.out = paths.asset('arena', name)

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    if os.path.exists(args.out):
        os.remove(args.out)
    built = build(args.out, subset=args.subset, world_path=args.world)
    print(f'wrote {args.out}')
    print(f'{len(built)} static box colliders, subset={args.subset}')


if __name__ == '__main__':
    main()
