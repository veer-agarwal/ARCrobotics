"""Assemble the Phase 1 stage: the arena and one Sentry.

Imports `omni` and `pxr`, so it can only be imported after `SimulationApp`
has started.

Every prim path goes through `namespace`. It is empty in Phase 1, where there
is one robot. Giving each robot its own namespace is all a second robot would
need here; nothing in this module assumes there is exactly one.
"""
import math
import os

import omni.usd
from isaacsim.core.utils.stage import add_reference_to_stage
from pxr import Gf, PhysxSchema, UsdGeom, UsdLux

from . import paths
from .scene_constants import (ARENA_FILES, FLOOR_TOP_Z,  # noqa: F401
                              SPAWN_CLEARANCE, START_POSES)


def robot_path(namespace=''):
    return f'/World/{namespace}sentry' if namespace else '/World/sentry'


def _require(path, hint):
    if not os.path.exists(path):
        raise SystemExit(f'missing asset: {path}\nbuild it with: {hint}')
    return path


def build_stage(subset='full'):
    """Empty stage in metres with Z up, the arena, and lights."""
    stage = omni.usd.get_context().get_stage()
    # CONVENTIONS.md: set explicitly. Isaac defaults a new stage to cm.
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.Xform.Define(stage, '/World')
    stage.SetDefaultPrim(stage.GetPrimAtPath('/World'))

    arena = _require(paths.asset('arena', ARENA_FILES[subset]),
                     'scripts/build_assets.sh')
    add_reference_to_stage(arena, '/World/arc_field')

    UsdLux.DomeLight.Define(stage, '/World/DomeLight') \
        .CreateIntensityAttr().Set(1200.0)
    sun = UsdLux.DistantLight.Define(stage, '/World/Sun')
    sun.CreateIntensityAttr().Set(2500.0)
    sun.CreateAngleAttr().Set(0.53)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-45.0, 0.0, 30.0))
    return stage


def add_sentry(stage, start='red', namespace=''):
    """Reference the Sentry in at a start pose. Returns its root prim path."""
    path = robot_path(namespace)
    asset = _require(paths.asset('sentry', 'sentry.usda'),
                     'scripts/build_assets.sh')
    add_reference_to_stage(asset, path)
    x, y, yaw = START_POSES[start] if isinstance(start, str) else start
    xform = UsdGeom.Xformable(stage.GetPrimAtPath(path))
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(
        Gf.Vec3d(x, y, FLOOR_TOP_Z + SPAWN_CLEARANCE))
    xform.AddRotateZOp().Set(math.degrees(yaw))
    _tune_articulation(stage, path)
    return path


def _tune_articulation(stage, sentry_path):
    """PhysX settings the asset cannot carry.

    PhysxArticulationAPI registers with the USD schema registry only once an
    extension host is running, so the asset builders cannot apply it.

    Self-collision must be off: the wheels overlap the chassis box by 20 mm,
    as on the real robot, and turret_link is the wheel's grandparent, so PhysX
    collides them and the robot jams on spawn.
    """
    root = stage.GetPrimAtPath(f'{sentry_path}/base_footprint')
    api = PhysxSchema.PhysxArticulationAPI.Apply(root)
    api.CreateSolverPositionIterationCountAttr().Set(32)
    api.CreateSolverVelocityIterationCountAttr().Set(4)
    api.CreateEnabledSelfCollisionsAttr().Set(False)


def attach_camera(stage, sentry_path, camera, mount=None):
    """One RGB camera on camera_link, looking along that link's +X.

    A USD camera looks down its own -Z with +Y up. To look along the link's
    +X with the link's +Z up, RotateXYZ is (90, 0, -90) degrees. This differs
    from the ROS optical frame `camera_optical` by the 180 degree flip between
    "+Z forward, +Y down" and "-Z forward, +Y up".
    """
    urdf_mount = tuple(camera['mount_xyz'])
    mount = urdf_mount if mount is None else tuple(mount)
    path = f'{sentry_path}/camera_link/rgb'
    prim = UsdGeom.Camera.Define(stage, path)
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    # camera_link already sits at the URDF mount; apply only the difference.
    delta = tuple(m - u for m, u in zip(mount, urdf_mount))
    if any(abs(v) > 1e-9 for v in delta):
        xform.AddTranslateOp().Set(Gf.Vec3d(*delta))
    xform.AddRotateXYZOp().Set(Gf.Vec3f(90.0, 0.0, -90.0))

    # Solve the focal length for the Gazebo camera's field of view, so the
    # rendered image has the intrinsics /camera/camera_info will report.
    # Square pixels: the vertical aperture follows the image aspect ratio.
    aperture = 24.0
    focal = (aperture / 2.0) / math.tan(camera['hfov_rad'] / 2.0)
    prim.CreateHorizontalApertureAttr().Set(aperture)
    prim.CreateVerticalApertureAttr().Set(
        aperture * camera['height'] / camera['width'])
    prim.CreateFocalLengthAttr().Set(focal)
    # Near and far clip as the Gazebo sensor: 0.05 m to 30 m.
    prim.CreateClippingRangeAttr().Set(Gf.Vec2f(0.05, 30.0))
    return path
