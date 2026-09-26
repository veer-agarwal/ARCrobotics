"""Launch Gazebo Harmonic with an arena, spawn the Sentry (+ Odin1), bridge topics, run the
swerve controller and wheel odometry, and optionally RViz / Foxglove / a rosbag.

Examples
  ros2 launch sentry_sim sim.launch.py                                   # arc_arena, red start zone, RViz
  ros2 launch sentry_sim sim.launch.py start:=blue                       # blue start zone (x=5.25 y=-3 yaw=pi)
  ros2 launch sentry_sim sim.launch.py world:=test_arena start:=custom x:=0 y:=0 yaw:=0
  ros2 launch sentry_sim sim.launch.py headless:=true rviz:=false        # server only, no GUI (CI / Jetson)
  ros2 launch sentry_sim sim.launch.py gui:=false                        # server only but keep RViz
  ros2 launch sentry_sim sim.launch.py with_odin1:=false with_camera:=true
  ros2 launch sentry_sim sim.launch.py record:=true bag_dir:=/data/run1  # rosbag of the contract topics
  ros2 launch sentry_sim sim.launch.py foxglove:=true                    # foxglove_bridge on ws://localhost:8765
  ros2 launch sentry_sim sim.launch.py kill_stale:=false                 # do not pkill old gz sim / bridges
  ros2 launch sentry_sim sim.launch.py drive:=mecanum                    # mecanum wheels (spawns the SDF from build_model.py)
  ros2 launch sentry_sim sim.launch.py drive:=xdrive                     # 4 omni wheels, axles toward the centre

Launch arguments
  world       arc_arena | test_arena                       (arc_arena)
  drive       swerve | mecanum | xdrive                    (swerve)  passed to the xacro, swerve_controller and
                                                                    wheel_odometry. For mecanum/xdrive the model
                                                                    spawned into Gazebo is the SDF written by
                                                                    scripts/build_model.py (-file), so the mecanum
                                                                    roller friction directions are fixed in the
                                                                    body frame; swerve spawns from -topic robot_description.
  start       red | blue | custom                          (red)   red: x=-5.25 y=3.0 yaw=0
                                                                   blue: x=5.25 y=-3.0 yaw=3.14159
  x y yaw     spawn pose, used only when start:=custom     (red pose)
  headless    true => gz server only with --headless-rendering, no GUI, no RViz   (false)
  gui         run the Gazebo GUI client                    (not headless)
  rviz        run rviz2 with rviz/sentry.rviz              (true; forced off when headless)
  with_odin1  include the simulated Odin1 lidar + IMU      (true)
  with_camera include the simulated camera                 (false)
  record      ros2 bag record of the contract topics       (false)
  bag_dir     bag output directory                         (~/sentry_bags/<timestamp>)
  kill_stale  pkill leftover "gz sim" / parameter_bridge before starting   (true)
  foxglove    run foxglove_bridge                          (false)

Target: ROS 2 Humble + Gazebo Harmonic (gz-sim 8) via ros_gz.
"""
import datetime
import math
import os
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Start poses (x, y, yaw) in the arc_arena frame. Red starts top-left (-x, +y), facing +x.
START_POSES = {
    'red': (-5.25, 3.0, 0.0),
    'blue': (5.25, -3.0, math.pi),
}

# Swerve controller parameters (CONTRACT.md). Geometry must match urdf/sentry_dims.xacro.
SWERVE_PARAMS = {
    'wheel_x': 0.18, 'wheel_y': 0.18, 'wheel_radius': 0.065,
    'max_speed': 3.0, 'max_yaw_rate': 6.0, 'max_accel': 4.0, 'max_yaw_accel': 12.0,
    'steer_kp': 10.0, 'steer_max_rate': 12.0, 'steer_max_accel': 150.0, 'steer_tolerance': 0.35,
    'cmd_timeout': 0.5, 'cmd_latency': 0.02, 'rate': 100.0,
    'wheel_deadband': 0.3, 'wheel_max_rate': 50.0,
}

WHEEL_ODOM_PARAMS = {
    'wheel_x': 0.18, 'wheel_y': 0.18, 'wheel_radius': 0.065,
    'odom_frame': 'odom', 'base_frame': 'base_footprint', 'publish_tf': False,
}

BAG_TOPICS = ['/clock', '/tf', '/tf_static', '/odom', '/wheel_odom', '/odom_error', '/joint_states',
              '/cmd_vel', '/odin1/points', '/odin1/imu', '/swerve/state']


def _as_bool(value):
    return str(value).strip().lower() in ('true', '1', 'yes', 'on')


def _pkill(pattern):
    """pkill -f <pattern>; returns True if anything matched. Never raises."""
    try:
        return subprocess.run(['pkill', '-f', pattern], stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL).returncode == 0
    except Exception:  # pkill missing etc.
        return False


def _pgrep(pattern):
    """Return the list of PIDs whose command line matches <pattern> (empty on any error)."""
    try:
        out = subprocess.run(['pgrep', '-f', pattern], stdout=subprocess.PIPE,
                             stderr=subprocess.DEVNULL, text=True).stdout
        return [p for p in out.split() if p.strip()]
    except Exception:
        return []


def _find_build_model(pkg_share):
    """scripts/build_model.py: installed to lib/sentry_sim; fall back to the source tree next to share/."""
    candidates = []
    try:
        candidates.append(os.path.join(get_package_prefix('sentry_sim'), 'lib', 'sentry_sim', 'build_model.py'))
    except Exception:
        pass
    candidates.append(os.path.join(os.path.dirname(pkg_share), 'scripts', 'build_model.py'))  # share/../scripts
    candidates.append(os.path.join(pkg_share, '..', '..', '..', 'src', 'sentry_sim', 'scripts', 'build_model.py'))
    for c in candidates:
        if os.path.isfile(c):
            return os.path.abspath(c)
    raise RuntimeError('build_model.py not found; tried ' + ', '.join(candidates))


def _build_model(pkg_share, drive, with_odin1, with_camera):
    """Run scripts/build_model.py for a non-swerve drive. Returns (sdf_path or None, log messages)."""
    out_dir = f'/tmp/sentry_model_{os.getpid()}'
    script = _find_build_model(pkg_share)
    cmd = ['python3', script, '--drive', drive,
           '--with-odin1', 'true' if with_odin1 else 'false',
           '--with-camera', 'true' if with_camera else 'false',
           '--out-dir', out_dir]
    res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if res.returncode != 0:
        raise RuntimeError('build_model.py failed (exit {}):\n{}\n{}'.format(
            res.returncode, res.stdout.strip(), res.stderr.strip()))
    msgs = ['build_model: ' + line for line in (res.stdout + res.stderr).splitlines() if line.strip()]
    sdf = os.path.join(out_dir, 'sentry.sdf')
    return (sdf if os.path.isfile(sdf) else None), msgs


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('sentry_sim')
    lc = {name: LaunchConfiguration(name).perform(context) for name in (
        'world', 'drive', 'start', 'x', 'y', 'yaw', 'headless', 'gui', 'rviz', 'with_odin1', 'with_camera',
        'record', 'bag_dir', 'kill_stale', 'foxglove')}

    world = lc['world']
    drive = lc['drive'].strip().lower()
    if drive not in ('swerve', 'mecanum', 'xdrive'):
        raise RuntimeError(f"drive:={lc['drive']} must be one of swerve | mecanum | xdrive")
    headless = _as_bool(lc['headless'])
    gui = _as_bool(lc['gui']) and not headless
    rviz = _as_bool(lc['rviz']) and not headless
    with_odin1 = _as_bool(lc['with_odin1'])
    with_camera = _as_bool(lc['with_camera'])
    record = _as_bool(lc['record'])
    kill_stale = _as_bool(lc['kill_stale'])
    foxglove = _as_bool(lc['foxglove'])
    bag_dir = os.path.expanduser(lc['bag_dir'])

    # ---- spawn pose -------------------------------------------------------------------------
    start = lc['start'].strip().lower()
    if start in START_POSES:
        x, y, yaw = (str(v) for v in START_POSES[start])
    elif start == 'custom':
        x, y, yaw = lc['x'], lc['y'], lc['yaw']
    else:
        raise RuntimeError(f"start:={lc['start']} must be one of red | blue | custom")

    actions = []

    # ---- pre-check: stale Gazebo / bridge processes -----------------------------------------
    if kill_stale:
        killed = [p for p in ('gz sim', 'parameter_bridge') if _pkill(p)]
        time.sleep(1.0)
        msg = ('kill_stale: killed leftover ' + ', '.join(repr(p) for p in killed)
               if killed else 'kill_stale: no leftover gz sim / parameter_bridge processes')
        actions.append(LogInfo(msg=msg))
    else:
        pids = _pgrep('gz sim')
        if pids:
            actions.append(LogInfo(msg='WARNING: a Gazebo server is already running (PIDs '
                                   + ', '.join(pids) + '); topics/entities may collide. '
                                   'Use kill_stale:=true or set GZ_PARTITION.'))

    # ---- environment: append (never overwrite) GZ_SIM_RESOURCE_PATH --------------------------
    worlds_dir = os.path.join(pkg, 'worlds')
    existing = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    parts = [p for p in existing.split(':') if p]
    if worlds_dir not in parts:
        parts.append(worlds_dir)
    resource_path = ':'.join(parts)
    os.environ['GZ_SIM_RESOURCE_PATH'] = resource_path
    actions.append(SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path))

    # ---- Gazebo -----------------------------------------------------------------------------
    world_path = os.path.join(worlds_dir, world + '.sdf')
    if not os.path.isfile(world_path):
        raise RuntimeError(f'world file not found: {world_path} (world:=arc_arena|test_arena)')
    if headless:
        gz_args = '-r -s --headless-rendering ' + world_path
    elif not gui:
        gz_args = '-r -s ' + world_path
    else:
        gz_args = '-r ' + world_path
    actions.append(LogInfo(msg=f'gz sim {gz_args}'))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items()))

    # ---- robot description ------------------------------------------------------------------
    xacro_file = os.path.join(pkg, 'urdf', 'sentry.urdf.xacro')
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file,
                 ' drive:=', drive,
                 ' with_odin1:=', 'true' if with_odin1 else 'false',
                 ' with_camera:=', 'true' if with_camera else 'false']),
        value_type=str)
    actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                        name='robot_state_publisher', output='screen',
                        parameters=[{'robot_description': robot_description,
                                     'use_sim_time': True}]))

    # ---- spawn (delayed so the gz server is up and /robot_description is latched) -----------
    # swerve: spawn the URDF from /robot_description. mecanum/xdrive: spawn the SDF written by
    # scripts/build_model.py (body-frame fdir1 for the mecanum rollers); fall back to the URDF if
    # `gz sdf` was unavailable.
    spawn_source = ['-topic', 'robot_description']
    if drive != 'swerve':
        sdf_path, msgs = _build_model(pkg, drive, with_odin1, with_camera)
        actions += [LogInfo(msg=m) for m in msgs]
        if sdf_path:
            spawn_source = ['-file', sdf_path]
            actions.append(LogInfo(msg=f'drive={drive}: spawning {sdf_path}'))
        else:
            actions.append(LogInfo(msg=f'WARNING: drive={drive} but build_model.py produced no SDF (gz missing?); '
                                       'spawning the URDF from /robot_description instead. Mecanum roller '
                                       'friction directions will be WRONG (fdir1 not fixed in the body frame).'))
    actions.append(TimerAction(period=3.0, actions=[
        Node(package='ros_gz_sim', executable='create', name='spawn_sentry', output='screen',
             arguments=spawn_source + ['-name', 'sentry',
                                       '-x', x, '-y', y, '-z', '0.05', '-Y', yaw]),
    ]))

    # ---- ROS <-> GZ bridge ------------------------------------------------------------------
    actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge',
                        name='parameter_bridge', output='screen',
                        parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml'),
                                     'use_sim_time': True}]))

    # ---- controllers ------------------------------------------------------------------------
    actions.append(Node(package='sentry_sim', executable='swerve_controller.py',
                        name='swerve_controller', output='screen',
                        parameters=[dict(SWERVE_PARAMS, drive=drive, use_sim_time=True)]))
    actions.append(Node(package='sentry_sim', executable='wheel_odometry.py',
                        name='wheel_odometry', output='screen',
                        parameters=[dict(WHEEL_ODOM_PARAMS, drive=drive, use_sim_time=True)]))

    # ---- visualisation / tooling ------------------------------------------------------------
    if rviz:
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            arguments=['-d', os.path.join(pkg, 'rviz', 'sentry.rviz')],
                            parameters=[{'use_sim_time': True}]))
    if foxglove:
        actions.append(Node(package='foxglove_bridge', executable='foxglove_bridge',
                            name='foxglove_bridge', output='screen',
                            parameters=[{'use_sim_time': True}]))
    if record:
        topics = list(BAG_TOPICS)
        if with_camera:
            topics += ['/camera/image', '/camera/camera_info']
        actions.append(LogInfo(msg=f'recording bag to {bag_dir}'))
        actions.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', bag_dir] + topics,
                                      output='screen'))

    actions.append(LogInfo(msg=f'sentry_sim: world={world} drive={drive} start={start} pose=({x}, {y}, {yaw}) '
                               f'headless={headless} gui={gui} rviz={rviz} odin1={with_odin1} '
                               f'camera={with_camera} record={record} foxglove={foxglove}'))
    return actions


def generate_launch_description():
    default_bag = os.path.join('~', 'sentry_bags',
                               datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    red_x, red_y, red_yaw = START_POSES['red']
    headless = LaunchConfiguration('headless')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='arc_arena',
                              description='arc_arena | test_arena'),
        DeclareLaunchArgument('drive', default_value='swerve',
                              description='swerve | mecanum | xdrive'),
        DeclareLaunchArgument('start', default_value='red',
                              description='red | blue | custom (custom uses x y yaw)'),
        DeclareLaunchArgument('x', default_value=str(red_x), description='spawn x (m), start:=custom'),
        DeclareLaunchArgument('y', default_value=str(red_y), description='spawn y (m), start:=custom'),
        DeclareLaunchArgument('yaw', default_value=str(red_yaw),
                              description='spawn yaw (rad), start:=custom'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='gz server only with --headless-rendering; no GUI, no RViz'),
        DeclareLaunchArgument(
            'gui',
            default_value=PythonExpression(["'false' if '", headless,
                                            "'.lower() in ('true', '1', 'yes', 'on') else 'true'"]),
            description='run the Gazebo GUI (default: not headless)'),
        DeclareLaunchArgument('rviz', default_value='true', description='run rviz2'),
        DeclareLaunchArgument('with_odin1', default_value='true',
                              description='include the simulated Odin1 lidar + IMU'),
        DeclareLaunchArgument('with_camera', default_value='false',
                              description='include the simulated camera'),
        DeclareLaunchArgument('record', default_value='false',
                              description='ros2 bag record the contract topics'),
        DeclareLaunchArgument('bag_dir', default_value=default_bag,
                              description='bag output directory'),
        DeclareLaunchArgument('kill_stale', default_value='true',
                              description='pkill leftover gz sim / parameter_bridge first'),
        DeclareLaunchArgument('foxglove', default_value='false',
                              description='run foxglove_bridge'),
        OpaqueFunction(function=launch_setup),
    ])
