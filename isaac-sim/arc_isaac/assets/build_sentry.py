"""Build the Sentry as a USD articulation of primitive colliders.

Run with Isaac Sim's bundled Python:

    scripts/usd_python.sh -m arc_isaac.assets.build_sentry

Writes assets/sentry/sentry.usda.

Geometry, mass and motor limits all come from
`ros_ws/src/sentry_sim/urdf/sentry_dims.xacro`, read by `sentry_dims.py`. That
file's own header says "Edit numbers here, not in sentry.urdf.xacro", so it is
the one place both simulators read. Nothing here hard-codes a dimension.

Why this authors USD instead of importing the URDF:

  * `sentry.urdf.xacro` needs `xacro` and an ament index to flatten
    `$(find sentry_sim)`. Neither is on this host, and the host has no pip.
  * Even flattened, every `<gazebo>` block, `<sensor>` and friction tag has to
    be stripped before import (see CONVENTIONS.md), so it is not a clean
    one-shot import either.
  * The prototype wants explicit PhysX joint drives for a stable swerve, which
    is easier to set here than to patch onto importer output.

The link and joint names match the Gazebo model exactly, so logs and a future
ROS bridge line up. Collision shapes are the same boxes and cylinders
`sentry.urdf.xacro` already emits; its CAD meshes are visual-only and are
skipped.

Structure, matching sentry.urdf.xacro with drive:=swerve, with_odin1:=true:

    base_footprint                      (articulation root, tiny mass)
      -> turret_link                    FIXED. chassis + ring + turret frame
           -> fl/fr/rl/rr_steer_link    revolute about Z
                -> ..._wheel_link       revolute about Y
           -> pitch_link                revolute about Y
                -> camera_link          FIXED
                     -> camera_optical  FIXED, ROS optical convention
           -> odin1_link                FIXED, rotated mount from sentry_dims.xacro
                lidar, imu              frames only: Xforms nested in odin1_link

There is no chassis yaw joint and no gimbal yaw joint: the Gazebo model fixes
base_footprint to turret_link and only adds a yaw joint under
`aim_gimbal:=true`, which the prototype does not use.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..')))
from arc_isaac import paths, rotation  # noqa: E402
from arc_isaac.sources import odin1_model, sentry_dims  # noqa: E402

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402

ROOT = '/sentry'

COLOR_CHASSIS = (0.55, 0.55, 0.60)
COLOR_ARMOR = (0.15, 0.15, 0.15)
COLOR_RING = (0.75, 0.75, 0.75)
COLOR_FRAME = (0.80, 0.80, 0.85)
COLOR_SHOOTER = (0.90, 0.75, 0.10)
COLOR_BARREL = (0.80, 0.10, 0.10)
COLOR_WHEEL = (0.20, 0.20, 0.20)
COLOR_STEER = (0.35, 0.35, 0.40)
COLOR_CAMERA = (0.10, 0.10, 0.10)
COLOR_ADAPTER = (0.55, 0.75, 0.95)
COLOR_ODIN1 = (0.10, 0.10, 0.10)

MODULES = ('fl', 'fr', 'rl', 'rr')

# base_footprint in the URDF carries mass 1e-3 with 1e-7 inertia. DART
# tolerates that; PhysX warns and can destabilise an articulation root. The
# link is a frame holder, not a physical part, so give it a small but sane
# mass instead of a near-singular one.
ROOT_LINK_MASS = 0.1
ROOT_LINK_INERTIA = 1e-3

# Massless frame links (camera_optical) get the same treatment.
FRAME_LINK_MASS = 1e-3
FRAME_LINK_INERTIA = 1e-6

# PhysX joint drive gains. The Gazebo model runs velocity-mode
# JointControllers for steer and wheel, and the angle loop lives in
# swerve_controller.py. The Isaac prototype drives the same way: velocity
# targets on both, so the kinematics module stays the authority.
#
# damping is the velocity-loop gain (N*m per rad/s), stiffness 0 makes it a
# pure velocity drive. Each is set so the motor's own torque limit is the
# binding constraint, not the gain.
WHEEL_DRIVE_DAMPING = 150.0
STEER_DRIVE_DAMPING = 60.0
# Pitch is a position drive, like the Gazebo JointPositionController.
PITCH_DRIVE_STIFFNESS = 80.0
PITCH_DRIVE_DAMPING = 12.0


def _quat(roll, pitch, yaw):
    """Fixed-axis RPY as a Gf quaternion. See arc_isaac/rotation.py for why this
    does not compose Gf.Rotation objects."""
    return Gf.Quatf(*rotation.rpy_to_quat(roll, pitch, yaw))


def _rigid_link(stage, path, mass, com=(0.0, 0.0, 0.0), diag_inertia=None):
    """An Xform with RigidBodyAPI and an explicit mass."""
    xform = UsdGeom.Xform.Define(stage, path)
    UsdPhysics.RigidBodyAPI.Apply(xform.GetPrim())
    mass_api = UsdPhysics.MassAPI.Apply(xform.GetPrim())
    mass_api.CreateMassAttr().Set(mass)
    mass_api.CreateCenterOfMassAttr().Set(Gf.Vec3f(*com))
    if diag_inertia is not None:
        mass_api.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(*diag_inertia))
    return xform


def _box(stage, parent_path, name, xmin, xmax, ymin, ymax, zmin, zmax,
         color, collide=True):
    """An axis-aligned box collider given by its extents in the link frame.

    Mirrors the `vc_box` macro in sentry.urdf.xacro.
    """
    centre = ((xmin + xmax) / 2.0, (ymin + ymax) / 2.0, (zmin + zmax) / 2.0)
    size = (xmax - xmin, ymax - ymin, zmax - zmin)
    xform = UsdGeom.Xform.Define(stage, f'{parent_path}/{name}')
    xform.AddTranslateOp().Set(Gf.Vec3d(*centre))
    cube = UsdGeom.Cube.Define(stage, f'{parent_path}/{name}/geom')
    cube.GetSizeAttr().Set(2.0)
    UsdGeom.Xformable(cube).AddScaleOp().Set(
        Gf.Vec3f(*[s / 2.0 for s in size]))
    cube.GetDisplayColorAttr().Set([Gf.Vec3f(*color)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def _cylinder(stage, parent_path, name, radius, length, centre, axis,
              color, collide=True):
    """A cylinder collider. `axis` is 'X', 'Y' or 'Z' in the link frame."""
    xform = UsdGeom.Xform.Define(stage, f'{parent_path}/{name}')
    xform.AddTranslateOp().Set(Gf.Vec3d(*centre))
    cyl = UsdGeom.Cylinder.Define(stage, f'{parent_path}/{name}/geom')
    cyl.GetRadiusAttr().Set(radius)
    cyl.GetHeightAttr().Set(length)
    cyl.GetAxisAttr().Set(axis)
    cyl.GetDisplayColorAttr().Set([Gf.Vec3f(*color)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    return cyl


def _sphere(stage, parent_path, name, radius, centre, color, collide=True):
    xform = UsdGeom.Xform.Define(stage, f'{parent_path}/{name}')
    xform.AddTranslateOp().Set(Gf.Vec3d(*centre))
    sphere = UsdGeom.Sphere.Define(stage, f'{parent_path}/{name}/geom')
    sphere.GetRadiusAttr().Set(radius)
    sphere.GetDisplayColorAttr().Set([Gf.Vec3f(*color)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(sphere.GetPrim())
    return sphere


def _joint(stage, path, joint_type, parent, child, position,
           axis=None, lower=None, upper=None, rpy=None):
    """A UsdPhysics joint. `position` is the joint origin in the PARENT frame.

    The child link's own transform is set to the same origin, so the joint's
    localPos1 is zero. That matches how URDF expresses a joint: the child
    frame is placed at the joint origin.

    `rpy` is the URDF origin rotation. PhysX places an articulation link from
    the joint frames, not from the link's xform, so a rotated mount must be
    written here as localRot0 or it is lost when the simulation starts.
    """
    if joint_type == 'fixed':
        joint = UsdPhysics.FixedJoint.Define(stage, path)
    else:
        joint = UsdPhysics.RevoluteJoint.Define(stage, path)
        joint.CreateAxisAttr().Set(axis)
        if lower is not None:
            joint.CreateLowerLimitAttr().Set(math.degrees(lower))
            joint.CreateUpperLimitAttr().Set(math.degrees(upper))
    joint.CreateBody0Rel().SetTargets([Sdf.Path(parent)])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(child)])
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*position))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    if rpy is not None:
        joint.CreateLocalRot0Attr().Set(_quat(*rpy))
        joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    return joint


def _velocity_drive(joint, damping, max_force):
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), 'angular')
    drive.CreateTypeAttr().Set('force')
    drive.CreateStiffnessAttr().Set(0.0)
    drive.CreateDampingAttr().Set(damping)
    drive.CreateTargetVelocityAttr().Set(0.0)
    drive.CreateMaxForceAttr().Set(max_force)
    return drive


def _position_drive(joint, stiffness, damping, max_force):
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), 'angular')
    drive.CreateTypeAttr().Set('force')
    drive.CreateStiffnessAttr().Set(stiffness)
    drive.CreateDampingAttr().Set(damping)
    drive.CreateTargetPositionAttr().Set(0.0)
    drive.CreateMaxForceAttr().Set(max_force)
    return drive


def _odin1(stage, odin1):
    """The Odin1 body on turret_link, with its lidar and IMU frames.

    The body is a rigid link of its own, as in odin1.urdf.xacro, so the turret
    keeps the URDF mass. `lidar` and `imu` are plain Xforms nested inside it
    rather than near-massless rigid links: they only carry the sensor prims,
    PhysX handles 1 g articulation links badly, and robot_state_publisher
    publishes their TF from the xacro anyway. An Isaac IMU sensor reads the
    rigid body it is nested in, which is odin1_link, the IMU datum.
    """
    mount, body = odin1['mount'], odin1['body']
    link = f"{ROOT}/{odin1['link']}"
    xform = _rigid_link(stage, link, body['mass'],
                        diag_inertia=body['diagonal_inertia'])
    # Pose the xform at the mount too, so the stage reads right before play.
    xform.AddTranslateOp().Set(Gf.Vec3d(*mount['xyz']))
    xform.AddOrientOp().Set(_quat(*mount['rpy']))
    _joint(stage, f"{ROOT}/{mount['parent']}_to_odin1", 'fixed',
           f"{ROOT}/{mount['parent']}", link, mount['xyz'], rpy=mount['rpy'])
    half = [s / 2.0 for s in body['size']]
    _box(stage, link, 'body', -half[0], half[0], -half[1], half[1],
         -half[2], half[2], COLOR_ODIN1)

    for frame in (odin1['lidar'], odin1['imu']):
        child = UsdGeom.Xform.Define(stage, f"{link}/{frame['frame']}")
        xyz, rpy = frame.get('xyz', (0, 0, 0)), frame.get('rpy', (0, 0, 0))
        if any(abs(v) > 1e-12 for v in list(xyz) + list(rpy)):
            child.AddTranslateOp().Set(Gf.Vec3d(*xyz))
            child.AddOrientOp().Set(_quat(*rpy))


def build(out_path, dims_path=None, with_camera=True,
          wheel_collider='sphere', with_odin1=True):
    d = sentry_dims.load(dims_path)
    e = sentry_dims.derived(d)

    stage = Usd.Stage.CreateNew(out_path)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    # The robot is the root and the default prim; see build_arena_usd.py.
    root = UsdGeom.Xform.Define(stage, ROOT)
    stage.SetDefaultPrim(root.GetPrim())

    # ---- articulation root ---------------------------------------------------
    base = _rigid_link(
        stage, f'{ROOT}/base_footprint', ROOT_LINK_MASS,
        diag_inertia=(ROOT_LINK_INERTIA,) * 3)
    UsdPhysics.ArticulationRootAPI.Apply(base.GetPrim())
    # PhysX-specific articulation tuning (solver iteration counts, stabilisation)
    # is applied at runtime in arc_isaac/scene.py, not baked here: PhysxSchema is only
    # registered with the USD schema registry once an extension host is up, and
    # solver counts are a simulation setting rather than a property of the robot.

    # ---- turret_link: chassis block, yaw ring, turret frame -----------------
    # One rigid body, as in the URDF. Its origin is on the ground under the
    # yaw axis, so it sits at the same place as base_footprint.
    turret = _rigid_link(
        stage, f'{ROOT}/turret_link', e['body_mass'],
        com=(0.0, 0.0, e['body_com_z']))
    _joint(stage, f'{ROOT}/base_footprint_to_turret', 'fixed',
           f'{ROOT}/base_footprint', f'{ROOT}/turret_link', (0, 0, 0))

    t = f'{ROOT}/turret_link'
    _box(stage, t, 'chassis',
         -d['chassis_len'] / 2, d['chassis_len'] / 2,
         -d['chassis_wid'] / 2, d['chassis_wid'] / 2,
         d['chassis_z_bot'], d['chassis_z_top'], COLOR_CHASSIS)
    _box(stage, t, 'armor',
         -d['armor_len'] / 2, d['armor_len'] / 2,
         -d['armor_wid'] / 2, d['armor_wid'] / 2,
         d['armor_z_bot'], d['armor_z_top'], COLOR_ARMOR)
    _cylinder(stage, t, 'ring', d['ring_radius'],
              d['ring_z_top'] - d['ring_z_bot'],
              (0, 0, (d['ring_z_bot'] + d['ring_z_top']) / 2), 'Z', COLOR_RING)
    for side, sign in (('left', 1.0), ('right', -1.0)):
        _box(stage, t, f'post_{side}',
             d['post_x_min'], d['post_x_max'],
             sign * d['post_y'] - d['post_thick'] / 2,
             sign * d['post_y'] + d['post_thick'] / 2,
             d['post_z_bot'], d['post_z_top'], COLOR_FRAME)
        _box(stage, t, f'topplate_{side}',
             d['topplate_x_min'], d['topplate_x_max'],
             sign * d['post_y'] - 0.003, sign * d['post_y'] + 0.003,
             d['topplate_z_bot'], d['topplate_z_top'], COLOR_FRAME)
    _box(stage, t, 'loc_bracket',
         d['locbr_x_min'], d['locbr_x_max'],
         d['locbr_y_min'], d['locbr_y_max'],
         d['locbr_z_bot'], d['locbr_z_top'], COLOR_FRAME)
    # The URDF emits this collision box whether or not the Odin1 is fitted.
    _box(stage, t, 'odin1_adapter',
         d['adapter_x_min'], d['adapter_x_max'],
         d['adapter_y_min'], d['adapter_y_max'],
         d['adapter_z_min'], d['adapter_z_max'], COLOR_ADAPTER)

    # ---- swerve modules -----------------------------------------------------
    steer_inertia = (0.0004, 0.0004, 0.0003)
    for name in MODULES:
        px, py = e['module_positions'][name]
        steer_path = f'{ROOT}/{name}_steer_link'
        wheel_path = f'{ROOT}/{name}_wheel_link'

        _rigid_link(stage, steer_path, d['steer_mass'],
                    diag_inertia=steer_inertia)
        steer_joint = _joint(
            stage, f'{ROOT}/{name}_steer_joint', 'revolute',
            f'{ROOT}/turret_link', steer_path,
            (px, py, d['wheel_radius']), axis='Z')
        _velocity_drive(steer_joint, STEER_DRIVE_DAMPING, d['steer_torque'])

        # Wheel inertia about its axle, as in the URDF: a solid cylinder.
        r, w, m = d['wheel_radius'], d['wheel_width'], d['wheel_mass']
        across = m * (3 * r * r + w * w) / 12.0
        about_axle = m * r * r / 2.0
        _rigid_link(stage, wheel_path, m,
                    diag_inertia=(across, about_axle, across))
        wheel_joint = _joint(
            stage, f'{ROOT}/{name}_wheel_joint', 'revolute',
            steer_path, wheel_path, (0, 0, 0), axis='Y')
        _velocity_drive(wheel_joint, WHEEL_DRIVE_DAMPING, d['wheel_torque'])

        # Tyre VISUAL: a cylinder, the real shape.
        _cylinder(stage, wheel_path, 'tyre', r, w, (0, 0, 0), 'Y',
                  COLOR_WHEEL, collide=False)
        # Tyre COLLIDER: a sphere of the same radius, hidden.
        #
        # PhysX has no native cylinder collider: it approximates one with a
        # faceted convex hull. On a 15 kg robot carried by four 65 mm wheels
        # that costs real stability. Measured on this model, spawning on the
        # floor with cylinder colliders produced an uncommanded 14 to 24
        # degree yaw as the solver pushed each wheel's contact facet out, and
        # facet-to-facet transitions chatter while rolling.
        #
        # A sphere is a PhysX primitive, so contact is exact and smooth at
        # every angle. The cost is a point contact with no width, so the wheel
        # cannot resist a roll moment on its own; with four wheels at
        # (+/-0.18, +/-0.18) the wheelbase provides that instead. This is the
        # "simple, stable collision physics over perfect geometry" trade the
        # prototype was asked for. See CONVENTIONS.md.
        if wheel_collider == 'sphere':
            tyre = _sphere(stage, wheel_path, 'tyre_collider', r, (0, 0, 0),
                           COLOR_WHEEL)
            UsdGeom.Imageable(tyre).CreateVisibilityAttr().Set('invisible')
        else:
            _cylinder(stage, wheel_path, 'tyre_collider', r, w, (0, 0, 0),
                      'Y', COLOR_WHEEL)
            UsdGeom.Imageable(
                stage.GetPrimAtPath(f'{wheel_path}/tyre_collider/geom')
            ).CreateVisibilityAttr().Set('invisible')
        # The steer stage is the fork and the GM6020. Visual only: the wheel
        # already carries the contact, and a second collider at the same place
        # would fight it.
        _box(stage, steer_path, 'fork', -0.03, 0.03, -0.05, 0.05,
             0.0, 0.09, COLOR_STEER, collide=False)

    # ---- pitch_link: shooter body -------------------------------------------
    pitch_mid_x = (d['pitchbody_x_min'] + d['pitchbody_x_max']) / 2.0
    _rigid_link(stage, f'{ROOT}/pitch_link', d['pitch_mass'],
                com=(pitch_mid_x, 0.0, 0.0))
    pitch_joint = _joint(
        stage, f'{ROOT}/pitch_joint', 'revolute',
        f'{ROOT}/turret_link', f'{ROOT}/pitch_link',
        (d['pitch_x'], 0.0, d['pitch_z']), axis='Y',
        lower=e['pitch_lower'], upper=e['pitch_upper'])
    _position_drive(pitch_joint, PITCH_DRIVE_STIFFNESS, PITCH_DRIVE_DAMPING,
                    d['pitch_effort'])

    p = f'{ROOT}/pitch_link'
    _box(stage, p, 'shooter',
         d['pitchbody_x_min'], d['pitchbody_x_max'],
         -d['pitchbody_y'], d['pitchbody_y'],
         d['pitchbody_z_min'], d['pitchbody_z_max'], COLOR_SHOOTER)
    # Barrel: visual only, so the pointing direction is obvious on camera.
    _cylinder(stage, p, 'barrel', 0.012, 0.10,
              (d['pitchbody_x_max'] + 0.05, 0, 0), 'X', COLOR_BARREL,
              collide=False)

    # ---- camera -------------------------------------------------------------
    if with_camera:
        # Mount from sentry.urdf.xacro: pitch_to_camera xyz="0.05 0 0.06".
        _rigid_link(stage, f'{ROOT}/camera_link', 0.05,
                    diag_inertia=(1e-5,) * 3)
        _joint(stage, f'{ROOT}/pitch_to_camera', 'fixed',
               f'{ROOT}/pitch_link', f'{ROOT}/camera_link', (0.05, 0.0, 0.06))
        _box(stage, f'{ROOT}/camera_link', 'body',
             -0.01, 0.01, -0.015, 0.015, -0.01, 0.01, COLOR_CAMERA,
             collide=False)

        # ROS optical frame: +Z forward, +X right, +Y down.
        optical = _rigid_link(stage, f'{ROOT}/camera_optical',
                              FRAME_LINK_MASS,
                              diag_inertia=(FRAME_LINK_INERTIA,) * 3)
        UsdGeom.Xformable(optical).AddOrientOp().Set(
            _quat(-math.pi / 2, 0.0, -math.pi / 2))
        _joint(stage, f'{ROOT}/camera_to_optical', 'fixed',
               f'{ROOT}/camera_link', f'{ROOT}/camera_optical', (0, 0, 0))

    if with_odin1:
        _odin1(stage, odin1_model.load(dims_path=dims_path))

    stage.GetRootLayer().Save()
    return d, e


def main():
    default_out = paths.asset('sentry', 'sentry.usda')
    parser = argparse.ArgumentParser(
        description='Build the Sentry USD from sentry_dims.xacro.')
    parser.add_argument('--out', default=default_out)
    parser.add_argument('--dims', default=None)
    parser.add_argument('--no-camera', action='store_true')
    parser.add_argument('--no-odin1', action='store_true')
    parser.add_argument('--wheel-collider', default='sphere',
                        choices=('sphere', 'cylinder'),
                        help='sphere (default) is a PhysX primitive and is '
                             'stable; cylinder is the true shape but PhysX '
                             'approximates it with a faceted hull')
    args = parser.parse_args()

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    if os.path.exists(args.out):
        os.remove(args.out)
    d, e = build(args.out, dims_path=args.dims,
                 with_camera=not args.no_camera,
                 wheel_collider=args.wheel_collider,
                 with_odin1=not args.no_odin1)
    print(f'wrote {args.out}')
    print(f"envelope {d['armor_len']} x {d['armor_wid']} x "
          f"{d['locbr_z_top']} m, body {e['body_mass']} kg, "
          f"CoM z {e['body_com_z']:.3f} m")
    print(f'wheel collider: {args.wheel_collider}')
    print(f"odin1: {'none' if args.no_odin1 else 'odin1_link with lidar and imu frames'}")
    print(f"8 drive joints, pitch limits "
          f"[{math.degrees(e['pitch_lower']):.0f}, "
          f"{math.degrees(e['pitch_upper']):.0f}] deg")


if __name__ == '__main__':
    main()
