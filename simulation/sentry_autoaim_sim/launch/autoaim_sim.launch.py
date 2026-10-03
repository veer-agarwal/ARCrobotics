"""Auto-aim simulation: the real CV_Detection tracker, processor and solver aiming the simulated Sentry's
gimbal at a moving target, with ideal (or degraded) detections and the Type C gimbal control emulated.

  ros2 launch sentry_autoaim_sim autoaim_sim.launch.py                         # static target, GUI + RViz
  ros2 launch sentry_autoaim_sim autoaim_sim.launch.py trajectory:=spin spin_rate:=6.0
  ros2 launch sentry_autoaim_sim autoaim_sim.launch.py trajectory:=strafe amplitude:=1.0 frequency:=0.5
  ros2 launch sentry_autoaim_sim autoaim_sim.launch.py headless:=true duration_s:=20   # one scored run, then exit

Data flow (all simulation time):
  aim_target_driver -> Gazebo target joints
  gt_armor_detector  -> detector/armors -> armor_tracker_node -> armor_processor_node -> aim_solver_node
  aim_solver_node    -> aim_solution -> typec_gimbal_emulator -> Gazebo gimbal yaw/pitch + gimbal/attitude
  aim_metrics        -> /aim/markers, /aim/error, /aim/command_error, /aim/hit, CSV in log_dir

Arguments (defaults in brackets):
  world [test_arena]  x y yaw [0 0 0]  headless [false]  rviz [true]
  trajectory [static] static | constant | strafe | circle | spin
  distance [3.0] m, bearing_deg [15] (right of the sentry heading), height [0.35] m plate-ring height,
  speed [1.0] m/s, amplitude [1.0] m, frequency [0.5] Hz, spin_rate [0; 6 for spin] rad/s,
  start_delay_s [3.0]
  aim_params [yolo_cpp/config/aim_params.yaml]  the CV_Detection parameters under test
  aim_set ['']  overrides on top of aim_params, space separated NODE.PARAM=VALUE, e.g.
                "aim_solver_node.actuator_delay_s=0.1 armor_tracker_node.velocity_filter_tau_s=0.05"
  firmware_variant [accel_limited] | rate_limited   plant_tau_s [0.035]  (config/typec_sentry.yaml)
  detector_rate [100] Hz, latency_s [0], position_noise_m [0], angle_noise_deg [0], dropout [0]
  bullet_speed [18.0] m/s (scoring; keep equal to the solver's default_bullet_speed_mps)
  duration_s [0 = run until Ctrl+C]  log_dir [~/sentry_autoaim_runs]  run_label ['']

Not a calibrated model of the real gimbal: see the package README. The simulation checks frames, signs,
convergence and limits; gain values transfer only after the plant is fitted to a logged real run.
"""
import math
import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from sentry_autoaim_sim.geometry import TargetGeometry, Trajectory
from sentry_autoaim_sim.target_model import target_sdf

ARGUMENTS = {
    'world': 'test_arena', 'x': '0.0', 'y': '0.0', 'yaw': '0.0', 'headless': 'false', 'rviz': 'true',
    'trajectory': 'static', 'distance': '3.0', 'bearing_deg': '15.0', 'height': '0.35', 'speed': '1.0',
    'amplitude': '1.0', 'frequency': '0.5', 'spin_rate': '0.0', 'start_delay_s': '3.0',
    'aim_params': '', 'aim_set': '', 'firmware_variant': 'accel_limited', 'plant_tau_s': '0.035',
    'detector_rate': '100.0', 'latency_s': '0.0', 'position_noise_m': '0.0', 'angle_noise_deg': '0.0',
    'dropout': '0.0', 'bullet_speed': '18.0', 'duration_s': '0.0', 'log_dir': '~/sentry_autoaim_runs',
    'run_label': '',
}


def _world_name(world_path):
    with open(world_path, encoding='utf-8') as f:
        match = re.search(r'<world\s+name\s*=\s*"([^"]+)"', f.read())
    return match.group(1) if match else os.path.splitext(os.path.basename(world_path))[0]


CV_NODES = ('armor_tracker_node', 'armor_processor_node', 'aim_solver_node')


def _parse_value(text):
    lowered = text.lower()
    if lowered in ('true', 'false'):
        return lowered == 'true'
    for kind in (int, float):
        try:
            return kind(text)
        except ValueError:
            pass
    return text


def _aim_overrides(text):
    """'node.param=value ...' -> {node: {param: value}} for the CV_Detection nodes."""
    overrides = {node: {} for node in CV_NODES}
    for item in text.split():
        key, sep, value = item.partition('=')
        node, dot, param = key.partition('.')
        if not sep or not dot or node not in CV_NODES:
            raise RuntimeError(f'aim_set entry {item!r} must be NODE.PARAM=VALUE with NODE one of '
                               + ', '.join(CV_NODES))
        overrides[node][param] = _parse_value(value)
    return overrides


def launch_setup(context):
    a = {name: LaunchConfiguration(name).perform(context) for name in ARGUMENTS}
    share = get_package_share_directory('sentry_autoaim_sim')
    sim_share = get_package_share_directory('sentry_sim')
    headless = a['headless'].lower() in ('true', '1', 'yes')
    aim_params = a['aim_params'] or os.path.join(
        get_package_share_directory('yolo_cpp'), 'config', 'aim_params.yaml')
    if not os.path.isfile(aim_params):
        raise RuntimeError(f'aim_params file not found: {aim_params}. Build CV_Detection (branch '
                           'gazebo-sim-CV) in this workspace, or pass aim_params:=<file>.')
    if a['firmware_variant'] not in ('accel_limited', 'rate_limited'):
        raise RuntimeError('firmware_variant must be accel_limited or rate_limited')
    sim = {'use_sim_time': True}
    overrides = _aim_overrides(a['aim_set'])

    trajectory = {
        'trajectory': a['trajectory'], 'sentry_x': float(a['x']), 'sentry_y': float(a['y']),
        'sentry_yaw': float(a['yaw']), 'bearing_deg': float(a['bearing_deg']), 'distance': float(a['distance']),
        'height': float(a['height']), 'speed': float(a['speed']), 'amplitude': float(a['amplitude']),
        'frequency': float(a['frequency']), 'spin_rate': float(a['spin_rate']),
    }
    world_path = os.path.join(sim_share, 'worlds', a['world'] + '.sdf')

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'sim.launch.py')),
            launch_arguments={
                'world': a['world'], 'start': 'custom', 'x': a['x'], 'y': a['y'], 'yaw': a['yaw'],
                'aim_gimbal': 'true', 'headless': a['headless'], 'rviz': 'false', 'chase': 'false',
                'with_camera': 'false',
            }.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='autoaim_bridge', output='screen',
             parameters=[{'config_file': os.path.join(share, 'config', 'autoaim_bridge.yaml')}, sim]),
    ]

    # Spawn the target once the world can create entities. Its start state comes from the trajectory.
    spin = trajectory['spin_rate'] or (6.0 if trajectory['trajectory'] == 'spin' else 0.0)
    start = Trajectory(trajectory['trajectory'], trajectory['sentry_x'], trajectory['sentry_y'],
                       trajectory['sentry_yaw'] - math.radians(trajectory['bearing_deg']),
                       distance=trajectory['distance'], z=trajectory['height'], spin_rate=spin).state(0.0)
    sdf = target_sdf(TargetGeometry(), trajectory['height'], start[0], start[1], start[3])
    service = f'/world/{_world_name(world_path)}/create'
    wait = ExecuteProcess(
        cmd=['bash', '-c', f'end=$((SECONDS + 120)); while [ $SECONDS -lt $end ]; do '
                           f'gz service -l 2>/dev/null | grep -qx "{service}" && exit 0; sleep 0.5; done; exit 1'],
        name='wait_for_world_target', output='screen')
    actions += [wait, RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=[
        Node(package='ros_gz_sim', executable='create', name='spawn_aim_target', output='screen',
             arguments=['-string', sdf, '-name', 'aim_target'])]))]

    actions += [
        Node(package='sentry_autoaim_sim', executable='aim_target_driver.py', name='aim_target_driver',
             output='screen', parameters=[trajectory, {'start_delay_s': float(a['start_delay_s'])}, sim]),
        Node(package='sentry_autoaim_sim', executable='gt_armor_detector.py', name='gt_armor_detector',
             output='screen', parameters=[{
                 'height': trajectory['height'], 'rate': float(a['detector_rate']),
                 'latency_s': float(a['latency_s']), 'position_noise_m': float(a['position_noise_m']),
                 'angle_noise_deg': float(a['angle_noise_deg']), 'dropout': float(a['dropout'])}, sim]),
        # The real auto-aim nodes from CV_Detection, unchanged, with the parameters under test.
    ] + [Node(package='yolo_cpp', executable=node, name=node, output='screen',
              parameters=[aim_params, overrides[node], sim]) for node in CV_NODES]
    typec = [os.path.join(share, 'config', 'typec_sentry.yaml')]
    if a['firmware_variant'] == 'rate_limited':
        typec.append(os.path.join(share, 'config', 'typec_sentry_main.yaml'))
    actions.append(Node(package='sentry_autoaim_sim', executable='typec_gimbal_emulator.py',
                        name='typec_gimbal_emulator', output='screen',
                        parameters=typec + [{'plant_tau_s': float(a['plant_tau_s'])}, sim]))
    metrics = Node(package='sentry_autoaim_sim', executable='aim_metrics.py', name='aim_metrics',
                   output='screen', parameters=[trajectory, {
                       'bullet_speed': float(a['bullet_speed']), 'duration_s': float(a['duration_s']),
                       'log_dir': a['log_dir'], 'run_label': a['run_label']}, sim])
    actions.append(metrics)
    if float(a['duration_s']) > 0:
        actions.append(RegisterEventHandler(OnProcessExit(target_action=metrics, on_exit=[
            LogInfo(msg='run finished; shutting down'), EmitEvent(event=Shutdown(reason='run finished'))])))
    if a['rviz'].lower() in ('true', '1', 'yes') and not headless:
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            arguments=['-d', os.path.join(share, 'rviz', 'autoaim.rviz')], parameters=[sim]))
    actions.append(LogInfo(msg=f"autoaim: trajectory={a['trajectory']} firmware={a['firmware_variant']} "
                               f"plant_tau={a['plant_tau_s']} latency={a['latency_s']} aim_params={aim_params} "
                               f"aim_set={a['aim_set'] or 'none'}"))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value) for name, value in ARGUMENTS.items()]
        + [OpaqueFunction(function=launch_setup)])
