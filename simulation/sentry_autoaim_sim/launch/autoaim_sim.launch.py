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
  gimbal_mode [fixed] | tracking
         fixed: the gimbal does not move (no yaw joint, no joint commands); the camera is camera_pose; the
                Type C firmware port is bypassed; the solver runs with compensate_gravity:=false (set here,
                not in CV_Detection) so the scored ray is a straight line of sight. Evaluates the tracker
                and predictor only.
         tracking: the previous behaviour: aim_gimbal yaw joint, Type C emulation, gravity compensation.
  camera_mode [none] | gazebo   gazebo (fixed mode only): a Gazebo camera at camera_pose with the
         camera_intrinsics block, bridged to /image_raw and /camera_info (frame camera_optical_frame), with
         static TF odom -> aim_camera_link -> camera_optical_frame. Not wired to a detector.
  world [arc_arena]  headless [false]  rviz [true]
  standalone [true]  false: a master launch owns the Gazebo world, the robot spawn,
         robot_state_publisher, /clock and RViz; this run starts only its own parts and passes
         standalone:=false to sentry_sim's sim.launch.py. Nothing spawns the Sentry then, so the
         caller must.
  enable_autoaim [true]  false: the scene only (Gazebo, the target and its driver, the bridge, the
         armor ground truth). No ground-truth detector, no CV_Detection nodes, no gimbal emulator and
         no scoring, so the gimbal does not move and the run needs no CV_Detection build.
  detection_source [ideal] | rendered   where detections come from. ideal: the ground-truth detector
         (gt_armor_detector.py), as before. rendered: also spawn the Gazebo camera at camera_pose with
         its CameraInfo (the same thing camera_mode:=gazebo does), for developing a rendered-image
         detector; detections still come from the ground-truth detector until one exists.
  armor_truth [auto]  publish exact armor-panel poses on /sim/armor_truth
         (vision_msgs/Detection3DArray, one entry per panel, simulation time). auto: on when
         ros-$ROS_DISTRO-vision-msgs is installed, off with a warning when it is not.
  truth_eval [auto]  measure the production aim solution against that truth: angular error, miss
         distance in metres at the plate plane, range error, which panel was selected
         (/aim/truth_error, and a summary in the log). auto: on with armor_truth and the aim stack.
         It complements aim_metrics.py, which still writes the CSVs and the summary row.
  lite [auto]  lighter rendering for WSL2 (sentry_sim sim.launch.py lite; auto: GAZEBO_LITE=1); also skips RViz
  team [red] | blue  Sentry side; the target's light bars take the enemy colour
  camera_standoff [-2.0]  world x of the Sentry camera on the red side (mirrored for blue). The capture
                  point is hidden behind the field walls from the Red Starting Zone; -5.2 shows that.
  target [plate] | robot   what the Sentry aims at. plate: the chassis box with one armor plate
                  (target_model.py), as before. robot: robot 2 (robot_model.py), a solid opponent with
                  four plates 0.26 m from its spin axis, leaning back 15 deg; walls and the Sentry block
                  it, the ground-truth detector, the armor truth and the metrics see all four plates, and
                  aim_target_driver.py drives it with velocity commands. The trajectories, the keyboard
                  modes and the controller work on either.
  start [auto] | red | blue | custom   where the Sentry spawns. auto: camera_standoff on the team's side,
                  facing the capture point (the layout above). red / blue / custom (with x y yaw): the
                  sentry_sim spawn of the same name, as a nav run uses. The target still starts at the
                  capture point, and camera_pose follows the Sentry's camera mount (sentry_autoaim_sim/layout.py).
  x, y, yaw ['']  spawn pose for start:=custom

  Passed to sentry_sim's sim.launch.py (see its docstring), so an auto-aim run takes the nav sim's options:
  with_camera [false] (the robot's operator camera), enable_camera [auto], enable_lidar [auto],
  foxglove [false], record [false], bag_dir [''= sim.launch.py's], physics_step [''], real_time_factor [''],
  control_rate [''], kill_stale [true], chase [true]
  rviz_config ['' = rviz/autoaim.rviz]  an RViz file, or the name of one in this package's rviz/
  namespace ['']  robot namespace, passed to sim.launch.py (see there). The aim nodes (ground-truth detector,
                  CV_Detection nodes, Type C emulator, metrics) run in it, so aim_solution, gimbal/attitude,
                  detector/armors, /aim/* and the aim camera's /image_raw, /camera_info move under
                  /<namespace>. The target (/aim_target/*) and the armor truth (/sim/armor_truth) stay shared.
  camera_pose ['']  'x y z yaw' of the Sentry camera in the world (zero pitch/roll); empty = from team and
                  camera_standoff at the Sentry camera mount height (z 0.554). Shared by the ground truth,
                  the metrics and the Gazebo camera. Lens and gate: config/camera.yaml.
  target_offset_x, target_offset_y [0 0]  world offset of the target's whole trajectory
  plate_height [0.192] world z of the target plate centre (0.18 m above the 0.012 m floor top)
  trajectory [static] static | constant | strafe | circle | spin | keyboard   (the target starts at the capture
         point; keyboard: then ./arc control (I/J/K/L) moves it, inside the arena walls)
  speed [1.0] m/s (constant), amplitude [per trajectory, TRAJECTORY_DEFAULTS], frequency [per trajectory]
  Hz or rev/s, spin_rate [6 for spin, else 0] rad/s, start_delay_s [3.0]
  target_speed_scale [0.5] multiplies speed, spin_rate and frequency: same shapes, slower
  The launch samples the trajectory and logs its x/y range, its clearance to the arena boxes and whether
  the plate stays in the camera image; amplitudes are sized for the default camera_standoff.
  aim_params [yolo_cpp/config/aim_params.yaml]  the CV_Detection parameters under test
  aim_set ['']  overrides on top of aim_params, space separated NODE.PARAM=VALUE, e.g.
                "aim_solver_node.actuator_delay_s=0.1 armor_tracker_node.velocity_filter_tau_s=0.05"
  firmware_variant [accel_limited] | rate_limited   plant_tau_s [0.035]  (config/typec_sentry.yaml)
  detector_rate [100] Hz, latency_s [0], position_noise_m [0], angle_noise_deg [0], dropout [0]
  duration_s [0 = run until Ctrl+C]  log_dir [~/sentry_autoaim_runs]  run_label ['']

Not a calibrated model of the real gimbal: see the package README. The simulation checks frames, signs,
convergence and limits; gain values transfer only after the plant is fitted to a logged real run.
"""
import math
import os
import re
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import numpy as np

from sentry_sim import namespacing
from sentry_autoaim_sim import components
from sentry_autoaim_sim import geometry as g
from sentry_autoaim_sim import layout
from sentry_autoaim_sim import robot_model
from sentry_autoaim_sim import truth as truth_module
from sentry_autoaim_sim.camera import load_camera_config, parse_camera_pose
from sentry_autoaim_sim.params import TRAJECTORY_DEFAULTS
from sentry_autoaim_sim.geometry import Trajectory
from sentry_autoaim_sim.target_model import (CAMERA_FRAME, CAMERA_OPTICAL_FRAME, PLATE_FACE_X, PLATE_POSE_TOPIC,
                                             camera_sdf, light_bar_keypoints, plate_body_size,
                                             prepare_plate_model, target_sdf)

# Sentry camera mount in the base_footprint frame: sentry_sim pitch_to_camera (0.05, 0, 0.06) on pitch_link,
# whose axis is at (0, 0, 0.482) (sentry_dims.xacro pitch_z).
CAMERA_MOUNT = (0.05, 0.0, 0.542)
# trajectory:=keyboard keeps the target centre this far inside the arena's outer walls: wall thickness,
# the chassis half-diagonal and 0.1 m.
KEYBOARD_MARGIN_M = 0.6
TARGET_BODY_RADIUS = math.hypot(0.20, 0.20)   # half-diagonal of the 0.40 m chassis box
# Robot 2's collision box half-diagonal (robot_model.COLLISION_BOX).
ROBOT_BODY_RADIUS = math.hypot(robot_model.COLLISION_BOX[0] / 2.0, robot_model.COLLISION_BOX[1] / 2.0)
TARGETS = ('plate', 'robot')

# Floor top of the ARC 2026 field (worlds/arc_arena.sdf header); the Sentry stands on it.
FLOOR_TOP_Z = 0.012
CAPTURE_POINT = (0.0, 0.0)

ARGUMENTS = {
    'gimbal_mode': 'fixed', 'camera_mode': 'none', 'world': 'arc_arena', 'headless': 'false', 'rviz': 'true', 'lite': 'auto', 'team': 'red', 'camera_standoff': '-2.0',
    'standalone': 'true', 'enable_autoaim': 'true', 'detection_source': 'ideal', 'armor_truth': 'auto',
    'truth_eval': 'auto',
    'camera_pose': '', 'target_offset_x': '0.0', 'target_offset_y': '0.0',
    'plate_height': '0.192', 'trajectory': 'static', 'speed': '1.0', 'target_speed_scale': '0.5',
    'amplitude': '', 'frequency': '', 'spin_rate': '', 'start_delay_s': '3.0',
    'aim_params': '', 'aim_set': '', 'firmware_variant': 'accel_limited', 'plant_tau_s': '0.035',
    'detector_rate': '100.0', 'latency_s': '0.0', 'position_noise_m': '0.0', 'angle_noise_deg': '0.0',
    'dropout': '0.0', 'duration_s': '0.0', 'log_dir': '~/sentry_autoaim_runs',
    'run_label': '',
    'start': 'auto', 'x': '', 'y': '', 'yaw': '', 'rviz_config': '', 'namespace': '', 'target': 'plate',
    # ArcSim fault layer: the virtual Type C board reads its aim_solution from here (empty: aim_solution).
    'aim_command_topic': '',
    'gimbal_transport': 'ros', 'typec_serial_port': '/tmp/arc_typec',
}
# Passed straight to sentry_sim's sim.launch.py. The defaults are what this launch always gave it
# (with_camera false, chase true) or sim.launch.py's own; an empty value is left out so
# sim.launch.py keeps its default (bag_dir's is a timestamped directory).
SIM_PASSTHROUGH = {
    'shooter': 'false',
    'with_camera': 'false', 'enable_camera': 'auto', 'enable_lidar': 'auto', 'foxglove': 'false',
    'record': 'false', 'bag_dir': '', 'physics_step': '', 'real_time_factor': '', 'control_rate': '',
    'kill_stale': 'true', 'chase': 'true',
    # Production autonomy and the referee can share this launch's world and
    # Sentry. behavior_aim is false in Battle Practice because auto-aim owns
    # the existing Type C/gimbal path there.
    'autonomy': 'false', 'autonomy_profile': 'validation', 'ros_clock_hz': '', 'saved_map': '',
    'behavior_tree': '',
    'behavior': 'false', 'behavior_aim': 'true', 'referee_sim': 'false',
    # ArcSim hardware/fault layer (empty: sim.launch.py's defaults, unchanged).
    'chassis_cmd_topic': '', 'raw_sensor_topics': '',
}
ARGUMENTS.update(SIM_PASSTHROUGH)


def _world_name(world_path):
    with open(world_path, encoding='utf-8') as f:
        match = re.search(r'<world\s+name\s*=\s*"([^"]+)"', f.read())
    return match.group(1) if match else os.path.splitext(os.path.basename(world_path))[0]


CV_NODES = ('armor_tracker_node', 'armor_processor_node', 'aim_solver_node')
# Absolute topics of the aim nodes that belong to the robot being scored; a namespace remaps them into it.
AIM_TOPICS = ['/aim/commanded', '/aim/error', '/aim/hit', '/aim/markers', '/aim/plate_visible',
              '/aim/truth_error']
# Topics the auto-aim RViz configs display (autoaim.rviz, combined.rviz).
RVIZ_TOPICS = ['/robot_description', '/aim/markers', '/odin1/cloud_raw', '/robot/odometry']
# Bridge entries that stay shared in a namespace: the target is part of the scene, not of the robot.
SHARED_PREFIXES = ('/aim_target/',)


def _namespaced_bridge(config_path, namespace):
    """A copy of a bridge config with the robot's ROS topics under /<namespace> and the target's left
    shared. Returns its path (a per-user temp directory, like sim.launch.py's composed configs)."""
    with open(config_path, encoding='utf-8') as f:
        entries = yaml.safe_load(f)
    shared = namespacing.GLOBAL_TOPICS + tuple(
        e['ros_topic_name'] for e in entries if e.get('ros_topic_name', '').startswith(SHARED_PREFIXES))
    out_dir = os.path.join(tempfile.gettempdir(), f'sentry_sim_composed_{os.getuid()}')
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.splitext(os.path.basename(config_path))[0]
    out = os.path.join(out_dir, f'{stem}_{namespace}.yaml')
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(namespacing.bridge_entries(entries, namespace, shared), f, sort_keys=False)
    return out


def _cv_parameters(params_file, node, namespace):
    """The parameter file for a CV_Detection node, or, in a namespace, that node's section of it as a
    dict: the file's keys are bare node names, which match only nodes outside a namespace."""
    if not namespace:
        return params_file
    with open(params_file, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    merged = {}
    for key in ('/**', node, f'/{node}', f'/{namespace}/{node}'):
        merged.update((data.get(key) or {}).get('ros__parameters') or {})
    return merged
# The number painted on the target's plate. The ground-truth detector reports it in its detections and
# the ground-truth publisher puts it in the panel's class_id, so both read it from here.
TARGET_ARMOR_NUMBER = 3


def _has_vision_msgs():
    """True when vision_msgs is installed, which the armor ground-truth array needs. A host without it
    runs exactly as before: armor_truth:=auto then resolves to false with a warning."""
    try:
        import vision_msgs.msg  # noqa: F401
    except ImportError:
        return False
    return True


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


def _envelope(trajectory, world_path, camera_pose, camera_config, plate_model, face_x=PLATE_FACE_X,
              body_radius=TARGET_BODY_RADIUS):
    """Sample one full period (at least 20 s) of the trajectory against the arena and the camera, for the
    plate that faces the Sentry at the start (face_x ahead of the body centre)."""
    intrinsics, _, _ = load_camera_config(camera_config)
    keypoints = np.array(light_bar_keypoints(plate_model))
    period = 20.0
    if trajectory.kind == 'constant' and trajectory.speed > 0:
        period = max(period, 4.0 * trajectory.amplitude / trajectory.speed)
    elif trajectory.kind in ('strafe', 'circle') and trajectory.frequency > 0:
        period = max(period, 1.0 / trajectory.frequency)

    def keypoints_at(x, y, z, yaw):
        # Plate on the body's +x face, facing along yaw: +z (into the robot) points along yaw + pi.
        into = np.array([-math.cos(yaw), -math.sin(yaw), 0.0])
        y_axis = np.array([0.0, 0.0, -1.0])
        r = np.column_stack([np.cross(y_axis, into), y_axis, into])
        centre = np.array([x, y, z]) - into * face_x
        return (r @ keypoints.T).T + centre

    return g.trajectory_envelope(trajectory, period, g.world_collision_boxes(world_path), body_radius,
                                 keypoints_at, parse_camera_pose(camera_pose), intrinsics)


def launch_setup(context):
    a = {name: LaunchConfiguration(name).perform(context) for name in ARGUMENTS}
    share = get_package_share_directory('sentry_autoaim_sim')
    sim_share = get_package_share_directory('sentry_sim')
    # Which parts this run starts (sentry_autoaim_sim/components.py).
    flags = components.resolve(
        standalone=a['standalone'], rviz=a['rviz'], headless=a['headless'], lite=a['lite'],
        enable_autoaim=a['enable_autoaim'], detection_source=a['detection_source'],
        camera_mode=a['camera_mode'], armor_truth=a['armor_truth'], truth_eval=a['truth_eval'],
        lite_env=os.environ.get('GAZEBO_LITE', '') == '1', vision_msgs_available=_has_vision_msgs())
    aim_stack = flags['aim_stack']
    # The parameters under test live in CV_Detection, so only a run with the aim stack needs it built.
    aim_params = ''
    if aim_stack:
        aim_params = a['aim_params'] or os.path.join(
            get_package_share_directory('yolo_cpp'), 'config', 'aim_params.yaml')
        if not os.path.isfile(aim_params):
            raise RuntimeError(f'aim_params file not found: {aim_params}. Build CV_Detection (branch '
                               'gazebo-sim-CV) in this workspace, or pass aim_params:=<file>.')
    if a['firmware_variant'] not in ('accel_limited', 'rate_limited'):
        raise RuntimeError('firmware_variant must be accel_limited or rate_limited')
    try:
        ns = namespacing.validate(a['namespace'])
    except ValueError as error:
        raise RuntimeError(str(error)) from None
    # Keyword arguments for the robot's aim nodes: nothing at all without a namespace.
    in_ns = {'namespace': ns} if ns else {}
    aim_remaps = namespacing.remappings(ns, AIM_TOPICS)
    target = a['target'].strip().lower()
    if target not in TARGETS:
        raise RuntimeError('target must be one of ' + ' | '.join(TARGETS))
    robot = target == 'robot'
    plate_topics = robot_model.plate_topics() if robot else [PLATE_POSE_TOPIC]
    target_name = robot_model.ROBOT_NAME if robot else 'aim_target'
    sim = {'use_sim_time': True}
    overrides = _aim_overrides(a['aim_set'])
    if a['gimbal_mode'] == 'tracking':
        overrides['armor_tracker_node'].setdefault('camera_translation_m', [0.0, -0.06, 0.05])
    gimbal_mode = a['gimbal_mode'].lower()
    if gimbal_mode not in ('fixed', 'tracking'):
        raise RuntimeError('gimbal_mode must be fixed or tracking')
    fixed = gimbal_mode == 'fixed'
    if a['gimbal_transport'] not in ('ros', 'serial'):
        raise RuntimeError('gimbal_transport must be ros or serial')
    if fixed and a['gimbal_transport'] == 'serial':
        raise RuntimeError('gimbal_transport:=serial requires gimbal_mode:=tracking')
    solver_set = overrides['aim_solver_node']
    if fixed and 'compensate_gravity' not in solver_set:
        solver_set['compensate_gravity'] = False   # straight-line scoring in fixed mode; launch-level only
    yaml_gravity = True
    if aim_params:
        with open(aim_params, encoding='utf-8') as f:
            yaml_gravity = (yaml.safe_load(f) or {}).get('aim_solver_node', {}).get('ros__parameters', {}).get(
                'compensate_gravity', True)
    gravity_comp = bool(solver_set.get('compensate_gravity', yaml_gravity))

    # Team: red looks along +X from the red side, blue along -X from the blue side. With start:=auto the
    # camera is camera_standoff (mirrored for blue) and the base sits CAMERA_MOUNT[0] behind it; any other
    # start spawns the Sentry where sim.launch.py would (sentry_autoaim_sim/layout.py).
    team = a['team'].lower()
    if team not in ('red', 'blue'):
        raise RuntimeError('team must be red or blue')
    try:
        sentry_x, sentry_y, sentry_yaw = layout.sentry_pose(
            a['start'], a['x'], a['y'], a['yaw'], team, float(a['camera_standoff']), CAMERA_MOUNT[0],
            layout.start_poses(os.path.join(sim_share, 'launch', 'sim.launch.py'), a['world']))
    except ValueError as error:
        raise RuntimeError(str(error)) from None
    camera_x, camera_y = layout.camera_xy(sentry_x, sentry_y, sentry_yaw, CAMERA_MOUNT[0])
    # The target starts at the capture point whichever way the Sentry faces (0 in every auto layout).
    bearing = layout.bearing_deg(sentry_x, sentry_y, sentry_yaw, CAPTURE_POINT)
    enemy = 'blue' if team == 'red' else 'red'
    plate_height = float(a['plate_height'])
    distance = math.hypot(CAPTURE_POINT[0] - sentry_x, CAPTURE_POINT[1] - sentry_y)
    if a['trajectory'] not in TRAJECTORY_DEFAULTS:
        raise RuntimeError('trajectory must be one of ' + ', '.join(TRAJECTORY_DEFAULTS))
    defaults = TRAJECTORY_DEFAULTS[a['trajectory']]
    for key in ('amplitude', 'frequency', 'spin_rate'):
        a[key] = a[key] or str(defaults[key])
    speed_scale = float(a['target_speed_scale'])
    trajectory = {
        'trajectory': a['trajectory'], 'speed_scale': speed_scale, 'sentry_x': sentry_x, 'sentry_y': sentry_y,
        'sentry_yaw': sentry_yaw, 'bearing_deg': bearing, 'distance': distance,
        'height': plate_height, 'speed': float(a['speed']), 'amplitude': float(a['amplitude']),
        'frequency': float(a['frequency']), 'spin_rate': float(a['spin_rate']),
        'offset_x': float(a['target_offset_x']), 'offset_y': float(a['target_offset_y']),
    }
    camera_pose = a['camera_pose'].strip() or (
        f'{camera_x:.4f} {camera_y:.4f} {FLOOR_TOP_Z + CAMERA_MOUNT[2]:.4f} {sentry_yaw:.6f}')
    world_path = os.path.join(sim_share, 'worlds', a['world'] + '.sdf')
    plate_source = os.path.join(sim_share, 'models', 'armor_plate')
    plate_width, plate_body_height = plate_body_size(os.path.join(plate_source, 'model.sdf'))

    # Team-coloured copies of the plate model (with their pose publishers) where Gazebo can find them.
    model_root = os.path.join(os.path.expanduser(a['log_dir']), '.models')
    if robot:
        robot_model.prepare_robot_plates(plate_source, model_root, enemy)
    else:
        prepare_plate_model(plate_source, model_root, enemy)

    # A Gazebo partition of its own, so a stale or unrelated Gazebo server on the default partition
    # (gz transport ignores ROS_DOMAIN_ID) cannot answer this run's spawn requests or topics.
    partition = os.environ.get('GZ_PARTITION') or f"autoaim_{os.environ.get('ROS_DOMAIN_ID', '0')}"
    sim_arguments = {
        'world': a['world'], 'start': 'custom', 'x': f'{sentry_x:.4f}', 'y': f'{sentry_y:.4f}',
        'yaw': f'{sentry_yaw:.6f}',
        'aim_gimbal': 'false' if fixed else 'true', 'headless': a['headless'], 'rviz': 'false', 'lite': a['lite'],
        'gz_resource_path': model_root,
        'standalone': 'true' if flags['sim_standalone'] else 'false', 'namespace': ns,
    }
    sim_arguments.update({name: a[name] for name in SIM_PASSTHROUGH if a[name].strip()})
    autoaim_bridge = os.path.join(share, 'config', 'robot_bridge.yaml' if robot else 'autoaim_bridge.yaml')
    camera_bridge = os.path.join(share, 'config', 'camera_bridge.yaml')
    if ns:
        autoaim_bridge = _namespaced_bridge(autoaim_bridge, ns)
        camera_bridge = _namespaced_bridge(camera_bridge, ns)
    actions = [
        SetEnvironmentVariable('GZ_PARTITION', partition),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'sim.launch.py')),
            launch_arguments=sim_arguments.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='autoaim_bridge', output='screen',
             parameters=[{'config_file': autoaim_bridge}, sim]),
    ]

    # Spawn the target only after the Sentry exists (its odometry publisher advertises /odom). Two create
    # requests at once can make the Sentry's time out while the server loads the target, and the retry
    # then spawns a second, overlapping Sentry that blows up the contact solver.
    # `gz topic -l` is not enough: it also lists /odom as soon as the bridge subscribes to it, before the
    # Sentry exists. `gz topic -i` names the publishers.
    spin = trajectory['spin_rate'] or (6.0 if trajectory['trajectory'] == 'spin' else 0.0)
    start = Trajectory(trajectory['trajectory'], trajectory['sentry_x'], trajectory['sentry_y'],
                       trajectory['sentry_yaw'] - math.radians(trajectory['bearing_deg']),
                       distance=trajectory['distance'], z=trajectory['height'], spin_rate=spin)
    start.center0 = start.center0 + [trajectory['offset_x'], trajectory['offset_y']]
    envelope_traj = Trajectory(trajectory['trajectory'], sentry_x, sentry_y, sentry_yaw - math.radians(bearing),
                               distance=distance, z=plate_height, speed=trajectory['speed'] * speed_scale,
                               amplitude=trajectory['amplitude'], frequency=trajectory['frequency'] * speed_scale,
                               spin_rate=spin * speed_scale)
    envelope_traj.center0 = start.center0
    start = start.state(0.0)
    keyboard_bounds = list(g.field_bounds(g.world_collision_boxes(world_path), KEYBOARD_MARGIN_M))
    envelope = _envelope(envelope_traj, world_path, camera_pose, os.path.join(share, 'config', 'camera.yaml'),
                         os.path.join(plate_source, 'model.sdf'),
                         face_x=robot_model.ARMOR_RADIUS_M if robot else PLATE_FACE_X,
                         body_radius=ROBOT_BODY_RADIUS if robot else TARGET_BODY_RADIUS)
    # Spawned by file NAME through Gazebo's create service. ros_gz_sim create (-string, and -file, which
    # sends the file contents) leaves the plate_mount joint to the nested armor_plate unresolved: the plate
    # then falls, and with a collision it drove the physics engine to an ODE assertion crash.
    target_file = os.path.join(model_root, f'{target_name}.sdf')
    with open(target_file, 'w', encoding='utf-8') as f:
        if robot:
            f.write(robot_model.robot_sdf(plate_height, start[0], start[1], start[3], color=enemy))
        else:
            f.write(target_sdf(plate_height, start[0], start[1], start[3], color=enemy))
    service = f'/world/{_world_name(world_path)}/create'
    wait = ExecuteProcess(
        cmd=['bash', '-c', f'end=$((SECONDS + 120)); while [ $SECONDS -lt $end ]; do '
                           f'gz service -l 2>/dev/null | grep -qx "{service}" && '
                           f'gz topic -i -t /odom 2>/dev/null | grep -q "^Publishers" && exit 0; '
                           f'sleep 0.5; done; exit 1'],
        name='wait_for_world_target', output='screen')
    spawn = ['gz', 'service', '-s', service, '--reqtype', 'gz.msgs.EntityFactory', '--reptype',
             'gz.msgs.Boolean', '--timeout', '10000', '--req',
             f'sdf_filename: "{target_file}", name: "{target_name}"']
    spawns = [ExecuteProcess(cmd=spawn, name='spawn_aim_target', output='screen')]

    camera_mode = a['camera_mode'].lower()
    if camera_mode not in ('none', 'gazebo'):
        raise RuntimeError('camera_mode must be none or gazebo')
    if flags['camera_gazebo']:
        if not fixed:
            raise RuntimeError('a rendered camera needs gimbal_mode:=fixed (it sits at camera_pose): '
                               'camera_mode:=gazebo / detection_source:=rendered')
        intrinsics, _, _ = load_camera_config(os.path.join(share, 'config', 'camera.yaml'))
        cam_x, cam_y, cam_z, cam_yaw = (float(v) for v in camera_pose.split())
        camera_file = os.path.join(model_root, 'aim_camera.sdf')
        with open(camera_file, 'w', encoding='utf-8') as f:
            f.write(camera_sdf((cam_x, cam_y, cam_z), cam_yaw, intrinsics))
        spawns.append(ExecuteProcess(cmd=spawn[:-1] + [f'sdf_filename: "{camera_file}", name: "aim_camera"'],
                                     name='spawn_aim_camera', output='screen'))
        actions += [
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge', output='screen',
                 parameters=[{'config_file': camera_bridge}, sim], **in_ns),
            Node(package='tf2_ros', executable='static_transform_publisher', name='camera_link_tf',
                 arguments=['--x', str(cam_x), '--y', str(cam_y), '--z', str(cam_z), '--yaw', str(cam_yaw),
                            '--frame-id', 'odom', '--child-frame-id', CAMERA_FRAME], parameters=[sim]),
            Node(package='tf2_ros', executable='static_transform_publisher', name='camera_optical_tf',
                 arguments=['--roll', str(-math.pi / 2), '--yaw', str(-math.pi / 2), '--frame-id', CAMERA_FRAME,
                            '--child-frame-id', CAMERA_OPTICAL_FRAME], parameters=[sim]),
        ]
    actions += [wait, RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=spawns))]

    actions.append(
        Node(package='sentry_autoaim_sim', executable='aim_target_driver.py', name='aim_target_driver',
             output='screen', parameters=[trajectory, {'start_delay_s': float(a['start_delay_s']),
                                                       'keyboard_bounds': keyboard_bounds,
                                                       'target': target}, sim]))
    # Exact armor-panel poses straight from Gazebo, for validators, plots and tests. Independent of the
    # aim stack: the scene alone (enable_autoaim:=false) still publishes truth.
    if flags['armor_truth']:
        actions.append(Node(package='sentry_autoaim_sim', executable='armor_truth_publisher.py',
                            name='armor_truth_publisher', output='screen',
                            parameters=[{'team': enemy, 'world_frame': 'odom',
                                         'armor_number': TARGET_ARMOR_NUMBER, 'robot': target_name,
                                         'plate_topics': plate_topics}, sim]))
    if aim_stack:
        actions += [
            Node(package='sentry_autoaim_sim', executable='gt_armor_detector.py', name='gt_armor_detector',
                 output='screen', parameters=[{
                     'camera_source': 'fixed' if fixed else 'gimbal', 'camera_pose': camera_pose,
                     'world_sdf': world_path, 'armor_number': TARGET_ARMOR_NUMBER,
                     'plate_topics': plate_topics, 'rate': float(a['detector_rate']),
                     'latency_s': float(a['latency_s']), 'position_noise_m': float(a['position_noise_m']),
                     'angle_noise_deg': float(a['angle_noise_deg']), 'dropout': float(a['dropout'])}, sim],
                 remappings=aim_remaps, **in_ns),
            # The real auto-aim nodes from CV_Detection, unchanged, with the parameters under test.
        ] + [Node(package='yolo_cpp', executable=node, name=node, output='screen',
                  parameters=[_cv_parameters(aim_params, node, ns), overrides[node], sim], **in_ns)
             for node in CV_NODES]
        typec = [os.path.join(share, 'config', 'typec_sentry.yaml')]
        if a['firmware_variant'] == 'rate_limited':
            typec.append(os.path.join(share, 'config', 'typec_sentry_main.yaml'))
        actions.append(Node(package='sentry_autoaim_sim', executable='typec_gimbal_emulator.py',
                            name='typec_gimbal_emulator', output='screen',
                            parameters=typec + [{'plant_tau_s': float(a['plant_tau_s']), 'mode': gimbal_mode,
                                                 'camera_pose': camera_pose,
                                                 'transport': a['gimbal_transport'],
                                                 'serial_port': a['typec_serial_port']}, sim],
                            remappings=aim_remaps + ([('/aim_solution', a['aim_command_topic'].strip())]
                                                     if a['aim_command_topic'].strip() else []),
                            **in_ns))
        if a['gimbal_transport'] == 'serial':
            # The pinned executable retries until the virtual board's PTY exists.
            # Only this production bridge publishes gimbal/attitude in serial mode.
            actions.append(Node(package='yolo_cpp', executable='stm32_serial_bridge',
                                name='stm32_serial_bridge_node', output='screen',
                                parameters=typec + [{'serial_port': a['typec_serial_port'],
                                             'transmit_enable': True, 'receive_enable': True,
                                             'command_output_mode': 'absolute',
                                             'runtime_log_dir': os.path.join(
                                                 os.path.expanduser(a['log_dir']), 'serial')}, sim],
                                remappings=aim_remaps + ([('aim_solution', a['aim_command_topic'].strip())]
                                                         if a['aim_command_topic'].strip() else []),
                                **in_ns))
        metrics = Node(package='sentry_autoaim_sim', executable='aim_metrics.py', name='aim_metrics',
                       output='screen', parameters=[{
                           'gimbal_mode': gimbal_mode, 'camera_pose': camera_pose, 'gravity_comp': gravity_comp,
                           'team': team, 'trajectory': a['trajectory'], 'world': a['world'],
                           'target_speed_scale': speed_scale,
                           'firmware_variant': a['firmware_variant'], 'duration_s': float(a['duration_s']),
                           'log_dir': a['log_dir'], 'run_label': a['run_label'],
                           'plate_topics': plate_topics}, sim],
                       remappings=aim_remaps, **in_ns)
        actions.append(metrics)
        # The same solution measured against the published armor truth, in degrees and in metres.
        if flags['truth_eval']:
            actions.append(Node(package='sentry_autoaim_sim', executable='aim_truth_eval.py',
                                name='aim_truth_eval', output='screen',
                                parameters=[{'gimbal_mode': gimbal_mode, 'camera_pose': camera_pose,
                                             'gravity_comp': gravity_comp}, sim],
                                remappings=aim_remaps, **in_ns))
        if float(a['duration_s']) > 0:
            actions.append(RegisterEventHandler(OnProcessExit(target_action=metrics, on_exit=[
                LogInfo(msg='run finished; shutting down'), EmitEvent(event=Shutdown(reason='run finished'))])))
    else:
        actions.append(LogInfo(msg='enable_autoaim:=false: scene only. No ground-truth detector, no '
                                   'CV_Detection nodes, no gimbal emulator and no scoring, so the gimbal '
                                   'does not move and no run CSV is written.'))
    if flags['rviz']:
        rviz_config = a['rviz_config'].strip() or 'autoaim.rviz'
        if os.sep not in rviz_config:
            rviz_config = os.path.join(share, 'rviz', rviz_config if rviz_config.endswith('.rviz')
                                       else rviz_config + '.rviz')
        if not os.path.isfile(rviz_config):
            raise RuntimeError(f'rviz_config not found: {rviz_config}')
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            arguments=['-d', rviz_config], parameters=[sim],
                            remappings=namespacing.remappings(ns, RVIZ_TOPICS)))
    for warning in flags['warnings']:
        actions.append(LogInfo(msg='WARNING: autoaim: ' + warning))
    actions.append(LogInfo(msg=f"autoaim: standalone={flags['sim_standalone']} aim_stack={aim_stack} "
                               f"detection_source={flags['detection_source']} "
                               f"armor_truth={flags['armor_truth']} ({truth_module.PANEL_TRUTH_TOPIC}) "
                               f"truth_eval={flags['truth_eval']} namespace={ns or 'none'}"))
    actions.append(LogInfo(msg=f'autoaim: Gazebo partition {partition} (use GZ_PARTITION={partition} with gz CLI tools)'))
    actions.append(LogInfo(msg=f'autoaim: gimbal_mode {gimbal_mode}, gravity_comp {int(gravity_comp)}, '
                               f'camera_pose {camera_pose}'))
    actions.append(LogInfo(msg=f"autoaim: target={target} ({target_name}, {len(plate_topics)} plate(s))"))
    actions.append(LogInfo(msg=f"autoaim: team={team} start={a['start']} camera_x={camera_x:.2f} "
                               f"sentry=({sentry_x:.2f}, {sentry_y:.2f}, yaw {sentry_yaw:.2f}) "
                               f"target bearing {bearing:.1f} deg, {distance:.2f} m, {enemy}, plate at "
                               f"z={plate_height} body {plate_width * 1000:.0f}x{plate_body_height * 1000:.0f} mm"))
    if a['trajectory'] == 'keyboard':
        actions.append(LogInfo(msg='autoaim: trajectory keyboard: drive the target with ./arc control '
                                   '(I/J/K/L); centre kept inside x [{:.2f}, {:.2f}] y [{:.2f}, {:.2f}] m'
                                   .format(*keyboard_bounds)))
    warn = '' if envelope['in_view'] and envelope['clearance_m'] >= 0.5 else 'WARNING: '
    actions.append(LogInfo(msg=f"{warn}autoaim: trajectory {a['trajectory']} amplitude {trajectory['amplitude']} "
                               f"x [{envelope['x'][0]:.2f}, {envelope['x'][1]:.2f}] y [{envelope['y'][0]:.2f}, "
                               f"{envelope['y'][1]:.2f}] m, wall clearance {envelope['clearance_m']:.2f} m "
                               f"(need 0.5), plate always in the image: {envelope['in_view']}"))
    actions.append(LogInfo(msg=f"autoaim: trajectory={a['trajectory']} speed_scale={speed_scale} firmware={a['firmware_variant']} "
                               f"plant_tau={a['plant_tau_s']} latency={a['latency_s']} aim_params={aim_params} "
                               f"aim_set={a['aim_set'] or 'none'}"))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value) for name, value in ARGUMENTS.items()]
        + [OpaqueFunction(function=launch_setup)])
