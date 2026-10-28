"""Where things are. Pure standard library."""
import os

REPO_ROOT = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
# ARC_DEPS_DIR, ARC_PINS_FILE and ARC_TRACKING_FILE let the tests point arc at a
# temporary dependency root, so they never read or modify the real deps/.
DEPS_DIR = os.environ.get('ARC_DEPS_DIR') or os.path.join(REPO_ROOT, 'deps')
# ARC_RUNS_DIR lets the tests run the launcher without touching your runs/.
RUNS_DIR = os.environ.get('ARC_RUNS_DIR') or os.path.join(REPO_ROOT, 'runs')
SCENARIOS_DIR = os.path.join(REPO_ROOT, 'scenarios')
# Written but not runnable yet: each is refused with its blocker (docs/PARITY.md).
PLANNED_DIR = os.path.join(SCENARIOS_DIR, 'planned')
# ArcSim's own simulator packages (sentry_sim, sentry_autoaim_sim).
SIMULATION_DIR = os.path.join(REPO_ROOT, 'simulation')
CONTRACT_DIR = os.path.join(REPO_ROOT, 'contract')
PINS_FILE = os.environ.get('ARC_PINS_FILE') or os.path.join(REPO_ROOT, 'arc.repos')
TRACKING_FILE = (os.environ.get('ARC_TRACKING_FILE')
                 or os.path.join(REPO_ROOT, 'arc.tracking.repos'))

# A dependency may live somewhere other than deps/<name>, for example a
# developer's own working checkout. ARC_DEP_<NAME> overrides the location,
# with the name upper-cased and '-' replaced by '_':
#   ARC_DEP_CONTROLS_ODIN1_NAV=~/ARC-Robotics/controls_odin1_nav
ENV_PREFIX = 'ARC_DEP_'


def env_name(dep):
    return ENV_PREFIX + dep.upper().replace('-', '_')


def dep(name):
    """Path to a dependency checkout. It may not exist yet."""
    override = os.environ.get(env_name(name))
    if override:
        return os.path.normpath(os.path.expanduser(override))
    return os.path.join(DEPS_DIR, name)


def dep_file(name, *parts):
    """A file inside a dependency. Raises a clear error if it is missing."""
    root = dep(name)
    if not os.path.isdir(root):
        raise RuntimeError(f'{name} is not checked out at {root}. Run: ./arc bootstrap')
    path = os.path.join(root, *parts)
    if not os.path.exists(path):
        raise RuntimeError(f'{name}: {os.path.join(*parts)} does not exist at the pinned '
                           f'commit ({path})')
    return path
