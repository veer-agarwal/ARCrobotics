"""Gazebo backend: the existing Sentry simulation, wrapped, not copied.

Everything here drives `controls_odin1_nav/scripts/run-sim.sh` exactly as a
person would, from the pinned checkout in deps/. The image, the launch file,
the bridge and the checkers are all that repository's, unchanged. This module
only turns a scenario into run-sim.sh arguments, waits until the world is
really up, and runs the existing checks.

What it can run today, enforced by capability_errors():
  * one robot, a Sentry, control: stack (its /cmd_vel drives the chassis);
  * mode: free;
  * Odin1 LiDAR and IMU together (one xacro switch), and the operator camera;
  * no Nav2, auto-aim or referee yet: those are separate stacks, not wired in.
"""
import math
import os
import shlex

from .. import contract, paths

NAME = 'gazebo'
DEP = 'controls_odin1_nav'
# run-sim.sh's names; arc never renames them so its own commands keep working.
CONTAINER = 'ultraviolet-sentry-sim'
IMAGE = 'robomaster-nav:humble-sim'
DOMAIN_ENV = 'ODIN1_SIM_ROS_DOMAIN_ID'
# The sim container's ROS environment, as run-sim.sh builds it.
ROS_SETUP = ('source /opt/ros/humble/setup.bash && '
             'if [[ -f /opt/ros_gz/install/setup.bash ]]; then '
             'source /opt/ros_gz/install/setup.bash; fi')
WORKSPACE_SETUP = f'{ROS_SETUP} && source /workspace/ros_ws/install_docker/setup.bash'
# Named spawns sim.launch.py already knows as start:=red / start:=blue.
NAMED_STARTS = {('arc_2026_3v3', 'red_start'): 'red', ('arc_2026_3v3', 'blue_start'): 'blue'}


def run_sim():
    return paths.dep_file(DEP, 'scripts', 'run-sim.sh')


def smoke_test():
    return paths.dep_file(DEP, 'scripts', 'smoke_test.sh')


def built():
    return os.path.isfile(os.path.join(paths.dep(DEP), 'ros_ws', 'install_docker',
                                       'setup.bash'))


def capability_errors(scenario):
    errors = []
    if scenario['mode'] != 'free':
        errors.append(f'mode {scenario["mode"]} is not implemented yet; use mode: free')
    if 'gazebo_world' not in scenario['world_info']:
        errors.append(f'world {scenario["world"]} has no gazebo_world in scenarios/worlds.yaml')
    if len(scenario['robots']) != 1:
        errors.append(f'{len(scenario["robots"])} robots: the gazebo backend runs one robot '
                      'today (single-robot compatibility mode)')
    if scenario['referee']['enabled']:
        errors.append('referee.enabled: the referee is not wired into arc yet')
    for r in scenario['robots']:
        if r['control'] != 'stack':
            errors.append(f'{r["id"]}: control {r["control"]} is not supported yet; use stack')
        if r['sensors']['aim_camera']:
            errors.append(f'{r["id"]}: aim_camera is provided by the auto-aim simulation, '
                          'which arc does not start yet')
        if r['sensors']['odin1_lidar'] != r['sensors']['imu']:
            errors.append(f'{r["id"]}: odin1_lidar and imu are one device in this backend; '
                          'enable both or neither')
        for part in ('nav', 'autoaim'):
            if r['stack'][part]:
                errors.append(f'{r["id"]}: stack.{part} is not wired into arc yet')
        if r['stack']['detector'] != 'ground_truth':
            errors.append(f'{r["id"]}: the real detector needs a ROS image input it does '
                          'not have yet (known gap); use detector: ground_truth')
    return errors


def _num(value):
    # run-sim.sh accepts NAME:=VALUE with [A-Za-z0-9_.+-] only.
    text = f'{value:.6f}'.rstrip('0').rstrip('.')
    return '0' if text in ('-0', '') else text


def launch_args(scenario):
    """sim.launch.py arguments for this scenario, in a stable order."""
    robot = scenario['robots'][0]
    world = scenario['world_info']['gazebo_world']
    pose = robot['spawn']
    args = [f'world:={world}']
    start = NAMED_STARTS.get((scenario['world'], pose.get('name')))
    if start:
        args.append(f'start:={start}')
    else:
        args += ['start:=custom', f'x:={_num(pose["x"])}', f'y:={_num(pose["y"])}',
                 f'yaw:={_num(pose["yaw"])}']
    headless = scenario['display'] == 'headless'
    args += [f'headless:={str(headless).lower()}',
             f'rviz:={str(scenario["operator"]["rviz"] and not headless).lower()}',
             f'foxglove:={str(scenario["operator"]["foxglove"]).lower()}',
             # enable_lidar / enable_camera are sim.launch.py's aliases of
             # with_odin1 / with_camera. run-sim.sh accepts only letters and
             # underscores in argument names, so with_odin1 would be rejected.
             f'enable_lidar:={str(robot["sensors"]["odin1_lidar"]).lower()}',
             f'enable_camera:={str(robot["sensors"]["operator_camera"]).lower()}',
             f'record:={str(scenario["metrics"]["bag"]).lower()}']
    # Only when it differs from the world's own 1.0, so a default scenario runs
    # exactly like a plain `run-sim.sh sim` (no set_physics call at all).
    if scenario['time']['real_time_factor'] != 1.0:
        args.append(f'real_time_factor:={_num(scenario["time"]["real_time_factor"])}')
    if 'physics_hz' in scenario['time']:
        args.append(f'physics_step:={_num(1.0 / scenario["time"]["physics_hz"])}')
    return args


def env(scenario):
    return {DOMAIN_ENV: str(scenario['ros']['domain_id'])}


def prepare_commands(image_present, workspace_built):
    """run-sim.sh steps still needed before a run: build the image, then the package."""
    steps = []
    if not image_present:
        steps.append([run_sim(), 'image'])
    if not workspace_built:
        steps.append([run_sim(), 'build'])
    return steps


def start_command(scenario):
    return [run_sim(), 'sim'] + launch_args(scenario)


def required_topics(scenario):
    robot = scenario['robots'][0]
    names = ['/clock', '/robot/odometry', '/joint_states', '/tf']
    if robot['sensors']['odin1_lidar']:
        names += ['/odin1/cloud_raw', '/odin1/imu']
    if robot['sensors']['operator_camera']:
        names += ['/camera/image']
    return names


def gates(scenario):
    """Readiness gates, in order: (name, shell command run in the container, timeout s).

    Each must exit 0. They prove the world is up and data flows, not just that
    a process started.
    """
    robot = scenario['robots'][0]
    topics = ' '.join(shlex.quote(t) for t in required_topics(scenario))
    out = [
        ('clock', f'{ROS_SETUP} && timeout 120 ros2 topic echo --once /clock '
                  'rosgraph_msgs/msg/Clock >/dev/null', 150),
        ('topics', f'{ROS_SETUP} && for i in $(seq 60); do list=$(ros2 topic list); '
                   f'ok=1; for t in {topics}; do grep -qx "$t" <<<"$list" || ok=0; done; '
                   '[[ $ok == 1 ]] && exit 0; sleep 1; done; '
                   f'for t in {topics}; do grep -qx "$t" <<<"$list" || echo "missing: $t"; '
                   'done; exit 1', 90),
        ('odometry', f'{ROS_SETUP} && timeout 30 ros2 topic echo --once /robot/odometry '
                     'nav_msgs/msg/Odometry >/dev/null', 45),
    ]
    if robot['sensors']['odin1_lidar']:
        out.append(('lidar', f'{ROS_SETUP} && timeout 30 ros2 topic echo --once '
                             '--field header /odin1/cloud_raw sensor_msgs/msg/PointCloud2 '
                             '>/dev/null', 45))
    return out


def exec_command(docker, shell):
    return docker + ['exec', CONTAINER, 'bash', '-lc', shell]


def stop_command(docker):
    # run-sim.sh starts the container with `compose run --rm`, so stopping it
    # also removes it; its own EXIT trap then revokes the X display access.
    return docker + ['stop', '--time', '10', CONTAINER]


def check_commands(scenario, min_rtf=None):
    """The existing checkers, as (name, argv). All run unchanged."""
    robot = scenario['robots'][0]
    data = contract.load()
    smoke = [smoke_test(), '--container', CONTAINER]
    extra = []
    if min_rtf is not None:
        extra += ['--min-rtf', _num(min_rtf)]
    if not robot['sensors']['odin1_lidar']:
        # smoke_check.py's defaults assume the Odin1; give it the reduced set.
        for topic, hz in data['smoke_rates'].items():
            if not topic.startswith('/odin1/'):
                extra += ['--rate', f'{topic}={_num(hz)}']
        for parent, child in data['smoke_tf_edges']:
            if 'odin1' not in parent + child and child not in ('lidar', 'imu'):
                extra += ['--tf', f'{parent}:{child}']
    if extra:
        smoke += ['--'] + extra
    out = [('smoke', smoke)]
    if robot['sensors']['odin1_lidar']:
        out += [('odin1_cloud', [run_sim(), 'check']),
                ('interfaces_stopped', [run_sim(), 'check-interfaces', '--mode', 'stopped'])]
    return out


def drive_command():
    """Keyboard teleop on /cmd_vel, run-sim.sh's own drive_teleop.py."""
    return [run_sim(), 'drive']


def summary(scenario):
    robot = scenario['robots'][0]
    pose = robot['spawn']
    return (f'Gazebo, {scenario["world_info"]["gazebo_world"]}, {robot["id"]} at '
            f'({pose["x"]:.2f}, {pose["y"]:.2f}, {math.degrees(pose["yaw"]):.0f} deg), '
            f'domain {scenario["ros"]["domain_id"]}')
