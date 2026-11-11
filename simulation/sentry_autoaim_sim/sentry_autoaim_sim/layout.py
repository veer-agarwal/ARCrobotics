"""Where the Sentry stands in an auto-aim run, and where its camera and the target are from there.

start:=auto (the default) keeps the auto-aim layout: the Sentry stands so that its camera is at
camera_standoff on its team's side, facing the capture point. start:=red | blue | custom spawns it
where sentry_sim's sim.launch.py would (its START_POSES, or x y yaw), so the auto-aim pipeline runs
on the same robot a nav run uses. In every case the target starts at the capture point: the bearing
from the Sentry's heading to the capture point is what the trajectory is laid out along.

Pure Python, no ROS imports (test/test_layout.py).
"""
import ast
import math

STARTS = ('auto', 'red', 'blue', 'custom')


def start_poses(sim_launch_path, world=None):
    """The start poses {name: (x, y, yaw)} sim.launch.py uses in `world`: its WORLD_START_POSES entry
    for that world, else START_POSES. Read from sentry_sim's sim.launch.py, the one place they are
    defined. Parsed rather than imported, because importing a launch file runs its imports."""
    with open(sim_launch_path, encoding='utf-8') as f:
        tree = ast.parse(f.read(), filename=sim_launch_path)
    found = {}
    for node in tree.body:
        for name in ('START_POSES', 'WORLD_START_POSES'):
            if isinstance(node, ast.Assign) and any(
                    isinstance(t, ast.Name) and t.id == name for t in node.targets):
                found[name] = eval(compile(ast.Expression(node.value), sim_launch_path, 'eval'),  # noqa: S307
                                   {'__builtins__': {}, 'math': math})
    if 'START_POSES' not in found:
        raise RuntimeError(f'START_POSES not found in {sim_launch_path}')
    poses = found.get('WORLD_START_POSES', {}).get(world, found['START_POSES'])
    return {name: tuple(float(v) for v in pose) for name, pose in poses.items()}


def sentry_pose(start, x, y, yaw, team, camera_standoff, camera_mount_x, poses):
    """(x, y, yaw) of the Sentry's base. `start` is one of STARTS; x, y, yaw are the launch
    arguments as strings and are used only for start:=custom."""
    start = (start or 'auto').strip().lower()
    if start not in STARTS:
        raise ValueError(f'start:={start} must be one of ' + ' | '.join(STARTS))
    if start == 'auto':
        sentry_yaw = 0.0 if team == 'red' else math.pi
        camera_x = camera_standoff * (1.0 if team == 'red' else -1.0)
        return camera_x - camera_mount_x * math.cos(sentry_yaw), 0.0, sentry_yaw
    if start == 'custom':
        try:
            return float(x), float(y), float(yaw)
        except ValueError:
            raise ValueError(f'start:=custom needs numeric x, y and yaw (got x={x!r} y={y!r} '
                             f'yaw={yaw!r})') from None
    return poses[start]


def camera_xy(sentry_x, sentry_y, sentry_yaw, camera_mount_x):
    """World x, y of the camera mount, camera_mount_x ahead of the base along its heading."""
    return (sentry_x + camera_mount_x * math.cos(sentry_yaw),
            sentry_y + camera_mount_x * math.sin(sentry_yaw))


def bearing_deg(sentry_x, sentry_y, sentry_yaw, point):
    """Degrees from the Sentry's heading to `point`, positive clockwise (to the right), in (-180, 180].
    0 when the Sentry faces it, as in every start:=auto layout."""
    to_point = math.atan2(point[1] - sentry_y, point[0] - sentry_x)
    diff = math.atan2(math.sin(sentry_yaw - to_point), math.cos(sentry_yaw - to_point))
    return math.degrees(diff)
