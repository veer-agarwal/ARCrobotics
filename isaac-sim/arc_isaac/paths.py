"""Where this repository finds itself and the Gazebo-side sources it reads.

This repository does not copy the Sentry dimensions, the arena, or the swerve
kinematics. They stay in `controls_odin1_nav`, which both simulators read, so
the two cannot drift apart. `sources.lock` records which commit the committed
assets were built from; `scripts/check_sources.py` reports when it is stale.

The sibling checkout is found in this order:

    1. the ARC_CONTROLS_ROOT environment variable
    2. ../controls_odin1_nav, beside this repository

Pure standard library. Importable without Isaac Sim and without ROS.
"""
import os
import sys

REPO_ROOT = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
ASSETS = os.path.join(REPO_ROOT, 'assets')
LOCK_FILE = os.path.join(REPO_ROOT, 'sources.lock')

CONTROLS_ENV = 'ARC_CONTROLS_ROOT'

# Every file this repository reads from controls_odin1_nav, by short name.
# Paths are relative to that repository's root. Adding a read anywhere else
# without listing it here would escape sources.lock.
SOURCES = {
    'sentry_dims': 'ros_ws/src/sentry_sim/urdf/sentry_dims.xacro',
    'sentry_urdf': 'ros_ws/src/sentry_sim/urdf/sentry.urdf.xacro',
    'odin1_xacro': 'ros_ws/src/sentry_sim/urdf/odin1.urdf.xacro',
    'arena_sdf': 'ros_ws/src/sentry_sim/worlds/arc_arena.sdf',
    'gazebo_bridge': 'ros_ws/src/sentry_sim/config/gazebo_bridge.yaml',
    'swerve_kinematics': 'ros_ws/src/sentry_sim/sentry_sim/swerve_kinematics.py',
    'deployment': 'config/deployments/shanghai_sentry.yaml',
    # Read only by experimental/opponent.
    'armor_plate': 'ros_ws/src/sentry_sim/models/armor_plate/model.sdf',
    'target_model': 'ros_ws/src/sentry_autoaim_sim/sentry_autoaim_sim/target_model.py',
}

# Python packages imported in place rather than copied.
PACKAGE_DIRS = (
    'ros_ws/src/sentry_sim',
    'ros_ws/src/sentry_autoaim_sim',
)


def controls_root():
    """Root of the controls_odin1_nav checkout. Raises if it is not there."""
    root = os.environ.get(CONTROLS_ENV) or os.path.join(
        REPO_ROOT, '..', 'controls_odin1_nav')
    root = os.path.normpath(root)
    if not os.path.isdir(os.path.join(root, 'ros_ws', 'src', 'sentry_sim')):
        raise RuntimeError(
            f'controls_odin1_nav not found at {root}. Clone it beside this '
            f'repository or set {CONTROLS_ENV}. The committed assets under '
            'assets/ still load and run without it; only rebuilding them, the '
            'unit tests and the in-process demo drive need it.')
    return root


def source(name):
    """Absolute path of one Gazebo-side source file."""
    path = os.path.join(controls_root(), SOURCES[name])
    if not os.path.isfile(path):
        raise RuntimeError(f'{name}: {path} does not exist')
    return path


def add_gazebo_packages_to_path():
    """Make `sentry_sim` and `sentry_autoaim_sim` importable.

    `sentry_sim.swerve_kinematics` imports only `math`, and
    `sentry_autoaim_sim.geometry` only `numpy`, so neither needs ROS.
    """
    root = controls_root()
    for rel in PACKAGE_DIRS:
        path = os.path.join(root, rel)
        if path not in sys.path:
            sys.path.insert(0, path)


def asset(*parts):
    return os.path.join(ASSETS, *parts)
