"""Launch Gazebo Harmonic with an arena, spawn the Sentry (+ Odin1), bridge topics, run the
swerve controller and wheel odometry, and optionally RViz / Foxglove / a rosbag.

Examples
  ros2 launch sentry_sim sim.launch.py                                   # arc_arena, red start zone, RViz
  ros2 launch sentry_sim sim.launch.py start:=blue                       # blue start zone (x=5.25 y=0 yaw=pi)
  ros2 launch sentry_sim sim.launch.py world:=test_arena start:=custom x:=0 y:=0 yaw:=0
  ros2 launch sentry_sim sim.launch.py headless:=true rviz:=false        # server only, no GUI (CI / Jetson)
  ros2 launch sentry_sim sim.launch.py gui:=false                        # server only but keep RViz
  ros2 launch sentry_sim sim.launch.py with_odin1:=false with_camera:=true
  ros2 launch sentry_sim sim.launch.py record:=true bag_dir:=/data/run1  # rosbag of the contract topics
  ros2 launch sentry_sim sim.launch.py foxglove:=true                    # foxglove_bridge on ws://localhost:8765
  ros2 launch sentry_sim sim.launch.py kill_stale:=false                 # keep processes left by a previous run
  ros2 launch sentry_sim sim.launch.py drive:=mecanum                    # mecanum wheels (spawns the SDF from build_model.py)
  ros2 launch sentry_sim sim.launch.py drive:=xdrive                     # 4 omni wheels, axles toward the centre

Launch arguments
  world       a world file in worlds/, without .sdf        ($ARENA_VARIANT from config/targets.env, else arc_arena)
  drive       swerve | mecanum | xdrive                    (swerve)  passed to the xacro, swerve_controller and
                                                                    wheel_odometry. For mecanum/xdrive the model
                                                                    spawned into Gazebo is the SDF written by
                                                                    scripts/build_model.py (-file), so the mecanum
                                                                    roller friction directions are fixed in the
                                                                    body frame; swerve spawns from -topic robot_description.
  start       red | blue | custom                          (red)   red: x=-5.25 y=0 yaw=0
                                                                   blue: x=5.25 y=0 yaw=3.14159
                                                                   (arc_sentry_tournament and arc_2027_3v3:
                                                                   their own Starting Zones, WORLD_START_POSES)
  x y yaw     spawn pose, used only when start:=custom     (red pose)
  headless    true => gz server only with --headless-rendering, no GUI, no RViz   (false)
  gui         run the Gazebo GUI client                    (not headless)
  rviz        run rviz2 with rviz/sentry.rviz              (true; forced off when headless)
  with_odin1  include the simulated Odin1 lidar + IMU      (true)
  with_camera include the simulated camera                 (auto: true when the GUI runs, false when
                                                                    headless / gui:=false; explicit true/false wins)
  record      ros2 bag record of the contract topics       (false)
  bag_dir     bag output directory                         (~/sentry_bags/<timestamp>)
  kill_stale  stop processes a previous sentry_sim launch on this ROS_DOMAIN_ID / GZ_PARTITION left
              running (recorded in a pidfile). Other Gazebo instances are never touched.   (true)
  physics_step  physics step in seconds, set through the world's set_physics service once
              Gazebo is up                                 (empty: keep the world's 0.001)
              A larger step (0.002) raises the real-time factor on slower machines such as
              the Jetson Orin Nano, at some cost in contact accuracy.
  foxglove    run foxglove_bridge                          (false)
  lite        lighter rendering for WSL2 / WSLg: shadows off, the GUI scene updated at 30 Hz, a GUI
              without the entity tree and component inspector, no RViz, no robot camera unless
              with_camera:=true. Physics, the Odin1 lidar and every topic rate are unchanged.
              (auto: true iff the environment has GAZEBO_LITE=1)
  chase       third-person chase camera in the Gazebo GUI  (true; ignored when headless / gui:=false)
              V in the teleop cycles third -> first (rqt_image_view on /camera/image) -> free.
  gz_resource_path  extra ':'-separated directories for Gazebo model:// lookups   ('')
  standalone  true: this launch owns the shared, one-per-machine pieces: the Gazebo world and server,
              the robot spawn, robot_state_publisher, /clock in the bridge, RViz, the chase camera and
              kill_stale. false: another launch (a master launch running several stacks in one world)
              owns them, and this one starts only its own bridge, controller and odometry.
              The sensors, the GUI and lite rendering are unchanged either way.   (true)
              With standalone:=false nothing spawns the robot, so the caller must.
  enable_lidar, enable_camera, enable_rviz   aliases of with_odin1, with_camera and rviz
              (auto: follow those arguments; an explicit true/false wins). Disabling a sensor leaves it
              out of the robot description, so Gazebo never creates the sensor.   (auto)
  control_rate  swerve_controller.py update rate in Hz: how often it turns /cmd_vel into module
              commands. It does not change physics.                 (empty: the controller's 100 Hz)
  real_time_factor  Gazebo real-time factor, applied with physics_step through the world's set_physics
              service: 1.0 runs in real time, 2.0 twice as fast, 0.5 half speed, 0 as fast as the
              machine manages. Physics steps are unchanged (physics_step sets those).
                                                                    (empty: keep the world's value)
  ros_clock_hz  ROS /clock rate in Hz. Gazebo publishes its clock every physics step, and every
              node on sim time takes every tick; a limit (e.g. 200) relays it through a throttle
              instead, which is much cheaper on a busy PC. Physics and sensor rates are unchanged,
              but ROS nodes then see sim time in steps of 1/rate s. 0: every tick.
                                         (empty: autonomy_profile practice 100, otherwise every tick)
  aim_gimbal  gimbal yaw joint + kinematic yaw/pitch for the auto-aim sim (sentry_autoaim_sim)   (false)
  namespace   robot namespace, groundwork for several robots ('' = none, every name as before).
              namespace:=red_sentry moves this robot's ROS topics under /red_sentry (/clock, /tf and
              /tf_static stay shared), runs its nodes in that namespace and names the Gazebo model
              red_sentry. Gazebo topics and TF frames are not prefixed yet, so a world still holds one
              robot (sentry_sim/namespacing.py).                     ('')
  cad_visuals auto | true | false                          (auto)  CAD mesh visuals for turret_link / pitch_link
                                                                    (urdf/sentry_visuals.xacro, generated by
                                                                    scripts/gen_visuals.py, run by import_cad_meshes.py).
                                                                    auto = true iff <share>/meshes/cad/manifest.json
                                                                    exists. false = box model. Forwarded to the xacro
                                                                    and to build_model.py (mecanum / xdrive SDF).

Target: ROS 2 Humble + Gazebo Harmonic (gz-sim 8) via ros_gz.
"""
import datetime
import math
import os
import re
import subprocess
import sys
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, TimerAction)
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, EnvironmentVariable, FindExecutable, LaunchConfiguration,
                                  PythonExpression)
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue

import yaml

from sentry_sim import components, namespacing, odin1_cloud

# Start poses (x, y, yaw): the Red / Blue Starting Zone centres of the ARC 2026 field (worlds/arc_arena.sdf
# header; +X runs Red -> Blue, origin at the field centre). Red faces +X, Blue faces -X.
START_POSES = {
    'red': (-5.25, 0.0, 0.0),
    'blue': (5.25, 0.0, math.pi),
}
# Worlds with Starting Zones of their own: start:=red | blue uses these for the world named here and
# START_POSES otherwise. scenarios/worlds.yaml names the same poses red_start / blue_start.
WORLD_START_POSES = {
    # worlds/arc_sentry_tournament.sdf: the Starting Zone centres, facing the field centre.
    'arc_sentry_tournament': {
        'red': (-2.0, 2.0, -math.pi / 4),
        'blue': (2.0, -2.0, 3 * math.pi / 4),
    },
    # worlds/arc_2027_3v3.sdf: the Starting / Resupply Zone centres, facing the field centre.
    # (The 2026 poses above would put the robot on this field's Side Walls.)
    'arc_2027_3v3': {
        'red': (-5.25, -3.0, math.atan2(3.0, 5.25)),
        'blue': (5.25, -3.0, math.pi - math.atan2(3.0, 5.25)),
    },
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

BAG_TOPICS = ['/clock', '/tf', '/tf_static', '/robot/odometry', '/wheel_odom', '/odom_error', '/joint_states',
              '/cmd_vel', '/odin1/cloud_raw', '/odin1/imu', '/swerve/state',
              '/shooter/fire', '/referee_system/shoot_info', '/referee_system/attack_info']

# Absolute topic names the controller and odometry nodes use; a namespace remaps them into it.
SWERVE_TOPICS = (['/cmd_vel', '/joint_states', '/swerve/state']
                 + [f'/swerve/{m}/{kind}' for m in ('fl', 'fr', 'rl', 'rr') for kind in ('steer_vel', 'wheel')])
WHEEL_ODOM_TOPICS = ['/wheel_odom', '/odom_error', '/joint_states', '/robot/odometry']
# Topics rviz/sentry.rviz displays.
RVIZ_TOPICS = ['/robot_description', '/odin1/cloud_raw', '/robot/odometry', '/wheel_odom', '/camera/image']


def _as_bool(value):
    return str(value).strip().lower() in ('true', '1', 'yes', 'on')


# ---- own-process bookkeeping for kill_stale ------------------------------------------------------
# Every process this launch starts, and every descendant (gz spawns its server and GUI as children),
# is recorded as "pid starttime" in a pidfile per ROS_DOMAIN_ID / GZ_PARTITION. kill_stale stops only
# those PIDs, and only if /proc still shows the same start time, so a reused PID or an unrelated
# Gazebo instance is never signalled.
def _pidfile():
    state = os.environ.get('XDG_STATE_HOME') or os.path.join(os.path.expanduser('~'), '.local', 'state')
    key = f"domain{os.environ.get('ROS_DOMAIN_ID', '0')}_{os.environ.get('GZ_PARTITION', '') or 'default'}"
    return os.path.join(state, 'sentry_sim', f'launch_{key}.pids')


def _start_time(pid):
    """Process start time in clock ticks (field 22 of /proc/<pid>/stat), or None."""
    try:
        with open(f'/proc/{pid}/stat') as f:
            return f.read().rsplit(')', 1)[1].split()[19]
    except (OSError, IndexError):
        return None


def _descendants(pids):
    children = {}
    for entry in os.listdir('/proc'):
        if entry.isdigit():
            try:
                with open(f'/proc/{entry}/stat') as f:
                    ppid = int(f.read().rsplit(')', 1)[1].split()[1])
            except (OSError, IndexError, ValueError):
                continue
            children.setdefault(ppid, []).append(int(entry))
    found, stack = set(), list(pids)
    while stack:
        for child in children.get(stack.pop(), []):
            if child not in found:
                found.add(child)
                stack.append(child)
    return found


def _record_pids(pids):
    path = _pidfile()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    known = set()
    if os.path.exists(path):
        with open(path) as f:
            known = {line.split()[0] for line in f if line.strip()}
    with open(path, 'a') as f:
        for pid in sorted(set(pids)):
            start = _start_time(pid)
            if start is not None and str(pid) not in known:
                f.write(f'{pid} {start}\n')


def _record_tree(own_pids):
    """Record this launch's processes and all their current descendants."""
    _record_pids(set(own_pids) | _descendants(own_pids))


_WATCHDOG = """
import ast, os, sys, time
targets = ast.literal_eval(sys.argv[1])
def same(pid, start):
    try:
        with open(f'/proc/{pid}/stat') as f:
            return f.read().rsplit(')', 1)[1].split()[19] == start
    except (OSError, IndexError):
        return False
for delay, sig in ((4.0, 15), (4.0, 9)):
    time.sleep(delay)
    for pid, start in targets:
        if same(pid, start):
            try:
                os.kill(pid, sig)
            except OSError:
                pass
"""


def _kill_recorded():
    """Stop the processes a previous launch recorded; returns how many were still running."""
    path = _pidfile()
    if not os.path.exists(path):
        return 0
    alive = []
    with open(path) as f:
        for line in f:
            parts = line.split()
            if len(parts) == 2 and parts[0].isdigit() and _start_time(int(parts[0])) == parts[1]:
                alive.append(int(parts[0]))
    for sig in (15, 9):
        for pid in alive:
            try:
                os.kill(pid, sig)
            except OSError:
                pass
        if sig == 15 and alive:
            time.sleep(1.0)
            alive = [pid for pid in alive if _start_time(pid) is not None]
    os.remove(path)
    return len(alive) if alive else 0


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


def _build_model(pkg_share, drive, with_odin1, with_camera, cad_visuals=False):
    """Run scripts/build_model.py for a non-swerve drive. Returns (sdf_path or None, log messages)."""
    out_dir = f'/tmp/sentry_model_{os.getpid()}'
    script = _find_build_model(pkg_share)
    cmd = ['python3', script, '--drive', drive,
           '--with-odin1', 'true' if with_odin1 else 'false',
           '--with-camera', 'true' if with_camera else 'false',
           '--cad-visuals', 'true' if cad_visuals else 'false',
           '--out-dir', out_dir]
    res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if res.returncode != 0:
        raise RuntimeError('build_model.py failed (exit {}):\n{}\n{}'.format(
            res.returncode, res.stdout.strip(), res.stderr.strip()))
    msgs = ['build_model: ' + line for line in (res.stdout + res.stderr).splitlines() if line.strip()]
    sdf = os.path.join(out_dir, 'sentry.sdf')
    return (sdf if os.path.isfile(sdf) else None), msgs


def _world_name(world_path):
    """The <world name="..."> inside an SDF file; Gazebo's services are named after it."""
    with open(world_path, encoding='utf-8') as f:
        match = re.search(r'<world\s+name\s*=\s*"([^"]+)"', f.read())
    return match.group(1) if match else os.path.splitext(os.path.basename(world_path))[0]


def _world_physics(world_path):
    """(max_step_size, real_time_factor) from the world's <physics> block; gz-sim's own defaults if the
    world does not set them."""
    step, factor = '0.001', '1.0'
    try:
        with open(world_path, encoding='utf-8') as f:
            sdf = f.read()
    except OSError:
        return step, factor
    match = re.search(r'<max_step_size>\s*([0-9.eE+-]+)\s*</max_step_size>', sdf)
    if match:
        step = match.group(1)
    match = re.search(r'<real_time_factor>\s*([0-9.eE+-]+)\s*</real_time_factor>', sdf)
    if match:
        factor = match.group(1)
    return step, factor


WORLD_WAIT_S = 120   # wait_for_gz_world: how long the server may take to load the world


def _wait_for_world_script(world_name, physics_step, real_time_factor='', world_path=None,
                           timeout_s=WORLD_WAIT_S):
    """Shell script that waits until the world's create service exists (the server has loaded the
    world and can spawn), then optionally changes the physics step and the real-time factor. Exits 1 on
    timeout.

    set_physics takes both fields in one message, so the one that was not asked for is sent with the
    world's own value; sending 0 instead would stop the simulation or free-run it."""
    service = f'/world/{world_name}/create'
    physics = ''
    if physics_step or real_time_factor:
        world_step, world_factor = _world_physics(world_path) if world_path else ('0.001', '1.0')
        step = physics_step or world_step
        factor = real_time_factor or world_factor
        physics = (f'gz service -s /world/{world_name}/set_physics --reqtype gz.msgs.Physics '
                   f'--reptype gz.msgs.Boolean --timeout 3000 '
                   f'--req "max_step_size: {step}, real_time_factor: {factor}" '
                   f'&& echo "physics: step {step} s, real-time factor {factor}"; ')
    return (f'end=$((SECONDS + {timeout_s})); '
            f'while [ $SECONDS -lt $end ]; do '
            f'if gz service -l 2>/dev/null | grep -qx "{service}"; then '
            f'echo "Gazebo world {world_name} is ready"; {physics}exit 0; fi; '
            f'sleep 0.5; done; '
            f'echo "Gazebo did not offer {service} within {timeout_s} s" >&2; exit 1')


GUI_WAIT_S = 60   # wait_for_gz_gui: how long the GUI may take to start following the world


def _wait_for_gui_script(world_name, timeout_s=GUI_WAIT_S):
    """Shell script that waits until the GUI subscribes to /world/<name>/state. The gz GUI takes one full
    snapshot of the world and only then subscribes to the state updates, so an entity spawned between the
    two never reaches it (missing from the entity tree and the 3D view; the server has it). Exits 1 on
    timeout."""
    topic = f'/world/{world_name}/state'
    return (f'end=$((SECONDS + {timeout_s})); '
            f'while [ $SECONDS -lt $end ]; do '
            f'if gz topic -i -t {topic} 2>/dev/null | grep -q "^Subscribers"; then '
            # The subscriber is visible to discovery a moment before the server's publisher connects.
            f'sleep 1; echo "Gazebo GUI is following {topic}"; exit 0; fi; '
            f'sleep 0.5; done; '
            f'echo "The Gazebo GUI did not subscribe to {topic} within {timeout_s} s" >&2; exit 1')


def _bridge_config_without_clock(config_path):
    """Copy of the bridge config with the /clock entry removed, for standalone:=false. Returns its
    path; the file lives next to the lite worlds in a per-user temp directory."""
    with open(config_path, encoding='utf-8') as f:
        entries = yaml.safe_load(f)
    out_dir = os.path.join(tempfile.gettempdir(), f'sentry_sim_composed_{os.getuid()}')
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, 'gazebo_bridge_no_clock.yaml')
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(components.bridge_entries_without_clock(entries), f, sort_keys=False)
    return out


def _bridge_config_with_clock_topic(config_path):
    """Copy of the bridge config with Gazebo's clock on components.CLOCK_RAW_TOPIC, for a
    ros_clock_hz limit (a throttle publishes /clock from it). Returns its path."""
    with open(config_path, encoding='utf-8') as f:
        entries = yaml.safe_load(f)
    out_dir = os.path.join(tempfile.gettempdir(), f'sentry_sim_composed_{os.getuid()}')
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, os.path.splitext(os.path.basename(config_path))[0] + '_clock_raw.yaml')
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(components.bridge_entries_with_clock_topic(entries), f, sort_keys=False)
    return out


def _relocated_bridge_config(config_path, topics, prefix='/arc/raw'):
    """Copy of the bridge config with the listed ROS topics moved under `prefix` (ArcSim's fault
    layer republishes them on their real names). Returns its path."""
    with open(config_path, encoding='utf-8') as f:
        entries = yaml.safe_load(f)
    for entry in entries:
        if entry.get('ros_topic_name') in topics:
            entry['ros_topic_name'] = prefix + entry['ros_topic_name']
    out_dir = os.path.join(tempfile.gettempdir(), f'sentry_sim_composed_{os.getuid()}')
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, os.path.splitext(os.path.basename(config_path))[0] + '_relocated.yaml')
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(entries, f, sort_keys=False)
    return out


def _namespaced_bridge_config(config_path, namespace):
    """Copy of a bridge config with this robot's ROS topics under /<namespace> (namespacing.py).
    Returns its path, next to the no-clock copy."""
    with open(config_path, encoding='utf-8') as f:
        entries = yaml.safe_load(f)
    out_dir = os.path.join(tempfile.gettempdir(), f'sentry_sim_composed_{os.getuid()}')
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.splitext(os.path.basename(config_path))[0]
    out = os.path.join(out_dir, f'{stem}_{namespace}.yaml')
    for entry in entries:
        if entry.get('gz_topic_name') == '/sentry/small_shooter/shoot':
            entry['gz_topic_name'] = f'/{namespace}/small_shooter/shoot'
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(namespacing.bridge_entries(entries, namespace), f, sort_keys=False)
    return out


LITE_STATE_HZ = 30   # SceneBroadcaster updates sent to the GUI per second in lite mode (default 60)


def _lite_world(world_path):
    """Copy of the world for lite:=true: shadows off (scene and every light) and the GUI scene updates
    capped at LITE_STATE_HZ. Physics, sensors and models are untouched; models still resolve through
    GZ_SIM_RESOURCE_PATH. Returns the path of the copy."""
    with open(world_path, encoding='utf-8') as f:
        sdf = f.read()
    sdf = sdf.replace('<cast_shadows>true</cast_shadows>', '<cast_shadows>false</cast_shadows>')
    if '<scene>' in sdf:
        if '<shadows>' in sdf:
            sdf = re.sub(r'<shadows>\s*true\s*</shadows>', '<shadows>false</shadows>', sdf)
        else:
            sdf = sdf.replace('<scene>', '<scene>\n      <shadows>false</shadows>', 1)
    else:
        sdf = sdf.replace('</world>', '  <scene><shadows>false</shadows></scene>\n  </world>', 1)
    sdf, n = re.subn(r'(<plugin filename="gz-sim-scene-broadcaster-system"[^>]*?)\s*/>',
                     rf'\1><state_hertz>{LITE_STATE_HZ}</state_hertz></plugin>', sdf, count=1)
    if n == 0:
        sdf = re.sub(r'(<plugin filename="gz-sim-scene-broadcaster-system"[^>]*>)',
                     rf'\1<state_hertz>{LITE_STATE_HZ}</state_hertz>', sdf, count=1)
    out_dir = os.path.join(tempfile.gettempdir(), f'sentry_sim_lite_{os.getuid()}')
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, os.path.basename(world_path))
    with open(out, 'w', encoding='utf-8') as f:
        f.write(sdf)
    return out


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('sentry_sim')
    lc = {name: LaunchConfiguration(name).perform(context) for name in (
        'world', 'drive', 'start', 'x', 'y', 'yaw', 'headless', 'gui', 'rviz', 'with_odin1', 'with_camera',
        'record', 'bag_dir', 'kill_stale', 'foxglove', 'chase', 'cad_visuals', 'physics_step',
        'aim_gimbal', 'shooter', 'gz_resource_path', 'lite', 'standalone', 'enable_lidar', 'enable_camera',
        'enable_rviz', 'control_rate', 'real_time_factor', 'namespace', 'chassis_cmd_topic',
        'raw_sensor_topics', 'autonomy', 'autonomy_profile', 'ros_clock_hz', 'profile_mapping_only',
        'behavior', 'behavior_aim', 'referee_sim', 'behavior_tree', 'saved_map')}

    try:
        ns = namespacing.validate(lc['namespace'])
    except ValueError as error:
        raise RuntimeError(str(error)) from None
    # Node keyword arguments for this robot's nodes: nothing at all without a namespace.
    in_ns = {'namespace': ns} if ns else {}
    entity = namespacing.entity_name(ns)

    world = lc['world']
    drive = lc['drive'].strip().lower()
    if drive not in ('swerve', 'mecanum', 'xdrive'):
        raise RuntimeError(f"drive:={lc['drive']} must be one of swerve | mecanum | xdrive")
    # Sensors, display and the shared singletons (sentry_sim/components.py; standalone, enable_*).
    flags = components.resolve(
        standalone=lc['standalone'], headless=lc['headless'], gui=lc['gui'], rviz=lc['rviz'],
        with_odin1=lc['with_odin1'], with_camera=lc['with_camera'], lite=lc['lite'], chase=lc['chase'],
        kill_stale=lc['kill_stale'], enable_lidar=lc['enable_lidar'], enable_camera=lc['enable_camera'],
        enable_rviz=lc['enable_rviz'], lite_env=os.environ.get('GAZEBO_LITE', '') == '1')
    autonomy = _as_bool(lc['autonomy'])
    standalone = _as_bool(lc['standalone'])
    headless = flags['headless']
    gui = flags['gui']
    lite = flags['lite']
    rviz = flags['rviz']
    with_odin1 = flags['lidar']
    with_camera = flags['camera']
    if autonomy and lc['autonomy_profile'] == 'practice':
        with_camera = False
    kill_stale = flags['kill_stale']
    chase = flags['chase']
    record = _as_bool(lc['record'])
    foxglove = _as_bool(lc['foxglove'])
    bag_dir = os.path.expanduser(lc['bag_dir'])
    # CAD mesh visuals: xacro cannot stat files, so 'auto' is resolved here (manifest present in the share dir)
    cad_manifest = os.path.join(pkg, 'meshes', 'cad', 'manifest.json')
    cad_arg = str(lc['cad_visuals']).strip().lower()
    cad_visuals = os.path.isfile(cad_manifest) if cad_arg in ('auto', '') else _as_bool(cad_arg)

    # ---- spawn pose -------------------------------------------------------------------------
    start = lc['start'].strip().lower()
    poses = WORLD_START_POSES.get(world, START_POSES)
    if start in poses:
        x, y, yaw = (str(v) for v in poses[start])
    elif start == 'custom':
        x, y, yaw = lc['x'], lc['y'], lc['yaw']
    else:
        raise RuntimeError(f"start:={lc['start']} must be one of red | blue | custom")

    actions = []

    # ---- pre-check: stale Gazebo / bridge processes -----------------------------------------
    if kill_stale:
        path = _pidfile()
        had_file = os.path.exists(path)
        stubborn = _kill_recorded()
        msg = (f'kill_stale: stopped the processes recorded in {path}' if had_file
               else 'kill_stale: no processes recorded by a previous launch')
        if stubborn:
            msg += f' ({stubborn} needed SIGKILL)'
        actions.append(LogInfo(msg=msg))
    elif standalone:
        pids = _pgrep('gz sim')
        if pids:
            actions.append(LogInfo(msg='WARNING: a Gazebo server is already running (PIDs '
                                   + ', '.join(pids) + '); topics/entities may collide. '
                                   'Use kill_stale:=true or set GZ_PARTITION.'))

    # ---- environment: append (never overwrite) GZ_SIM_RESOURCE_PATH --------------------------
    # worlds/ for the arena, models/ for model:// includes (armor_plate), and the PARENT of the share dir so
    # Gazebo resolves package://sentry_sim/meshes/... (it strips the scheme and looks for
    # sentry_sim/meshes/... under each resource path entry).
    worlds_dir = os.path.join(pkg, 'worlds')
    existing = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    parts = [p for p in existing.split(':') if p]
    extra_paths = [p for p in lc['gz_resource_path'].split(':') if p]
    for extra in [worlds_dir, os.path.join(pkg, 'models'), os.path.dirname(pkg)] + extra_paths:
        if extra not in parts:
            parts.append(extra)
    resource_path = ':'.join(parts)
    os.environ['GZ_SIM_RESOURCE_PATH'] = resource_path
    actions.append(SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path))
    plugin_path = os.path.join(get_package_prefix('sentry_sim'), 'lib')
    plugin_path += os.pathsep + os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    actions.append(SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', plugin_path))

    # ---- Gazebo -----------------------------------------------------------------------------
    world_path = os.path.join(worlds_dir, world + '.sdf')
    if not os.path.isfile(world_path):
        available = sorted(f[:-4] for f in os.listdir(worlds_dir) if f.endswith('.sdf'))
        raise RuntimeError(f'world file not found: {world_path} (world:= one of {", ".join(available)}; '
                           'the default comes from ARENA_VARIANT in config/targets.env)')
    physics_step = lc['physics_step'].strip()
    if physics_step:
        try:
            if not 0.0 < float(physics_step) <= 0.01:
                raise ValueError
        except ValueError:
            raise RuntimeError(f'physics_step:={physics_step} must be a step in seconds, '
                               'greater than 0 and at most 0.01') from None
    # real_time_factor scales simulated time against the wall clock; 0 means "as fast as possible".
    # It never changes the physics step, the sensor rates or any timestamp: those are simulated time.
    real_time_factor = lc['real_time_factor'].strip()
    if real_time_factor:
        try:
            if float(real_time_factor) < 0.0:
                raise ValueError
        except ValueError:
            raise RuntimeError(f'real_time_factor:={real_time_factor} must be a number >= 0 '
                               '(1.0 = real time, 0 = as fast as the machine manages)') from None
    control_rate = lc['control_rate'].strip()
    if control_rate:
        try:
            if not 0.0 < float(control_rate) <= 1000.0:
                raise ValueError
        except ValueError:
            raise RuntimeError(f'control_rate:={control_rate} must be a rate in Hz, greater than 0 '
                               'and at most 1000') from None
        control_rate = float(control_rate)
    if lite:
        world_path = _lite_world(world_path)
    # The server and the GUI are always two processes (-s, -g). A combined `gz sim -r FILE` makes the
    # server wait, without a timeout, for the GUI to publish the world once on /gazebo/starting_world
    # (cmdsim8.rb wait_gui). When gz-transport discovery is slow, that one message is lost and the server
    # never loads the world: 4 of 9 auto-aim container launches hung that way. -s and -g turn the
    # handshake off. The GUI starts only after wait_for_gz_world sees the world: a -g GUI that comes up
    # before the world exists can segfault at startup (2 of 17 container launches). The Sentry spawns
    # once the GUI follows the world (wait_for_gz_gui), so the GUI shows it.
    if headless:
        gz_args = '-r -s --headless-rendering ' + world_path
    else:
        gz_args = '-r -s ' + world_path
    gz_sim_launch = PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py'))
    gz_gui = []
    if gui and not headless:
        # GUI layout: the chase camera follows the Sentry from the start (config/gui.config).
        gui_config = os.path.join(pkg, 'config', 'gui_lite.config' if lite else 'gui.config')
        gui_args = f'-g --gui-config {gui_config}'
        # Scoped, so this include reads its own gz_args.
        gz_gui = [LogInfo(msg=f'gz sim {gui_args}'),
                  GroupAction([IncludeLaunchDescription(gz_sim_launch,
                                                        launch_arguments={'gz_args': gui_args}.items())])]
    if flags['gz_server']:
        actions.append(LogInfo(msg=f'gz sim {gz_args}'))
        actions.append(GroupAction([IncludeLaunchDescription(
            gz_sim_launch, launch_arguments={'gz_args': gz_args}.items())]))
    else:
        actions.append(LogInfo(msg='standalone:=false: not starting Gazebo; the master launch owns '
                                   f'the world ({world})'))

    # ---- robot description ------------------------------------------------------------------
    xacro_file = os.path.join(pkg, 'urdf', 'sentry.urdf.xacro')
    if autonomy:
        actions.append(LogInfo(msg='Autonomy integration baseline: ideal LiDAR range (noise sigma 0 m). '
                                   'Noisy-sensor robustness is not verified by this scenario.'))
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file,
                 ' drive:=', drive,
                 ' with_odin1:=', 'true' if with_odin1 else 'false',
                 ' odin_range_noise_stddev:=', '0.0' if autonomy else '0.03',
                 ' with_camera:=', 'true' if with_camera else 'false',
                 ' cad_visuals:=', 'true' if cad_visuals else 'false',
                 ' aim_gimbal:=', 'true' if _as_bool(lc['aim_gimbal']) else 'false',
                 ' shooter:=', 'true' if _as_bool(lc['shooter']) else 'false']),
        value_type=str)
    if flags['robot_state_publisher']:
        actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                            name='robot_state_publisher', output='screen',
                            parameters=[{'robot_description': robot_description,
                                         'use_sim_time': True}],
                            remappings=[('/tf', '/arc/odin/model_tf'),
                                        ('/tf_static', '/arc/odin/model_tf_static')] if autonomy else [],
                            **in_ns))

    # ---- spawn once the gz server has loaded the world (create waits for /robot_description) --
    # swerve: spawn the URDF from /robot_description. mecanum/xdrive: spawn the SDF written by
    # scripts/build_model.py (body-frame fdir1 for the mecanum rollers); fall back to the URDF if
    # `gz sdf` was unavailable.
    if flags['spawn']:
        spawn_source = ['-topic', namespacing.topic(ns, '/robot_description')]
        if drive != 'swerve':
            sdf_path, msgs = _build_model(pkg, drive, with_odin1, with_camera, cad_visuals)
            actions += [LogInfo(msg=m) for m in msgs]
            if sdf_path:
                spawn_source = ['-file', sdf_path]
                actions.append(LogInfo(msg=f'drive={drive}: spawning {sdf_path} (cad_visuals={cad_visuals})'))
            else:
                actions.append(LogInfo(msg=f'WARNING: drive={drive} but build_model.py produced no SDF (gz missing?); '
                                           'spawning the URDF from /robot_description instead. Mecanum roller '
                                           'friction directions will be WRONG (fdir1 not fixed in the body frame).'))
        wait_for_world = ExecuteProcess(
            cmd=['bash', '-c', _wait_for_world_script(_world_name(world_path), physics_step, real_time_factor,
                                                      world_path)],
            name='wait_for_gz_world', output='screen')
        actions.append(wait_for_world)
        spawn_sentry = Node(package='ros_gz_sim', executable='create', name='spawn_sentry', output='screen',
                            arguments=spawn_source + ['-name', entity,
                                                      '-x', x, '-y', y, '-z', '0.05', '-Y', yaw])

        def after_gui_wait(event, _context):
            if event.returncode == 0:
                return [spawn_sentry]
            # The simulation does not need the GUI: spawn anyway; the GUI may not show the Sentry.
            return [LogInfo(msg='WARNING: the Gazebo GUI is not following the world yet; spawning the '
                                'Sentry anyway. If the GUI does not show it, the server still has it.'),
                    spawn_sentry]

        def after_world_wait(event, _context):
            if event.returncode == 0:
                if not gz_gui:
                    return [spawn_sentry]
                # Spawn only once the GUI follows the world, or the GUI never shows the Sentry.
                wait_for_gui = ExecuteProcess(
                    cmd=['bash', '-c', _wait_for_gui_script(_world_name(world_path))],
                    name='wait_for_gz_gui', output='screen')
                return gz_gui + [wait_for_gui, RegisterEventHandler(OnProcessExit(
                    target_action=wait_for_gui, on_exit=after_gui_wait))]
            # Spawning into a world that never loaded only adds timeouts; stop the whole launch instead.
            return [LogInfo(msg=f'ERROR: Gazebo did not load world {_world_name(world_path)} within '
                                f'{WORLD_WAIT_S} s; stopping. Check the gz sim lines above, then launch again.'),
                    EmitEvent(event=Shutdown(reason='Gazebo world did not load'))]
        actions.append(RegisterEventHandler(OnProcessExit(target_action=wait_for_world,
                                                          on_exit=after_world_wait)))
    else:
        actions.append(LogInfo(msg='standalone:=false: not spawning the Sentry and not setting physics; '
                                   'the master launch owns both'))

    # ---- ROS <-> GZ bridge ------------------------------------------------------------------
    # bridge_clock=False (standalone:=false) bridges the same topics without /clock, which the launch
    # that owns the world publishes.
    bridge_config = os.path.join(pkg, 'config', 'gazebo_bridge.yaml')
    if autonomy:
        with open(bridge_config) as f:
            entries = yaml.safe_load(f)
        entries = [e for e in entries if e['ros_topic_name'] != '/tf']
        for entry in entries:
            if entry['ros_topic_name'] == '/robot/odometry':
                entry['ros_topic_name'] = '/arc/odin/pose_truth'
        with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as f:
            yaml.safe_dump(entries, f)
            bridge_config = f.name
        from sentry_sim.autonomy import actions as autonomy_actions
        if lc['autonomy_profile'] not in ('practice', 'validation'):
            raise RuntimeError('autonomy_profile must be practice or validation')
        actions.extend(autonomy_actions(profile=lc['autonomy_profile'],
                                        mapping_only=_as_bool(lc['profile_mapping_only']),
                                        behavior=_as_bool(lc['behavior']),
                                        behavior_aim=_as_bool(lc['behavior_aim']),
                                        referee=_as_bool(lc['referee_sim']),
                                        behavior_tree=lc['behavior_tree'],
                                        saved_map=lc['saved_map']))
    elif _as_bool(lc['referee_sim']):
        from sentry_sim.autonomy import referee_actions
        actions.extend(referee_actions())
    # ROS clock transport only: Gazebo still steps (and publishes its clock) every physics step,
    # and sensor rates are unchanged. With a limit, ROS nodes on sim time see time in steps of
    # 1/rate s, so their faster sim-time timers and now() stamps follow that step.
    clock_hz = components.ros_clock_rate(
        lc['ros_clock_hz'], practice=autonomy and lc['autonomy_profile'] == 'practice',
        match_autonomy=autonomy and _as_bool(lc['behavior']))
    if clock_hz and flags['bridge_clock']:
        bridge_config = _bridge_config_with_clock_topic(bridge_config)
        actions.append(Node(package='topic_tools', executable='throttle',
            name='arc_clock_throttle', output='screen',
            arguments=['messages', components.CLOCK_RAW_TOPIC, f'{clock_hz:g}', '/clock'],
            parameters=[{'use_wall_clock': True, 'lazy': False}],
            on_exit=[EmitEvent(event=Shutdown(reason='ROS clock throttle exited'))]))
        actions.append(LogInfo(msg=f'ROS /clock limited to {clock_hz:g} Hz (ros_clock_hz); '
                                   'Gazebo physics and sensor rates unchanged'))
    if not flags['bridge_clock']:
        bridge_config = _bridge_config_without_clock(bridge_config)
        actions.append(LogInfo(msg=f'bridge without /clock: {bridge_config}'))
    if ns:
        bridge_config = _namespaced_bridge_config(bridge_config, ns)
        actions.append(LogInfo(msg=f'bridge with ROS topics under /{ns}: {bridge_config}'))
    # ArcSim fault layer: these sensor topics are bridged under /arc/raw instead, and ArcSim's fault
    # relay republishes them on their real names with the injected faults. Empty: unchanged.
    raw_topics = [t.strip() for t in lc['raw_sensor_topics'].split(',') if t.strip()]
    if raw_topics:
        bridge_config = _relocated_bridge_config(bridge_config, raw_topics)
        actions.append(LogInfo(msg=f'bridge with {", ".join(raw_topics)} under /arc/raw: {bridge_config}'))
    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            pkg, 'launch', 'gazebo_bridge.launch.py')),
        launch_arguments={'config': bridge_config}.items())
    actions.append(GroupAction([PushRosNamespace(ns), bridge]) if ns else bridge)
    # Odin1 cloud: the bridge publishes the gpu_lidar cloud on a simulator-private topic and this
    # relay republishes it as /odin1/cloud_raw in the Odin1 driver's point layout
    # (sentry_sim/odin1_cloud.py), stamp unchanged.
    if with_odin1:
        cloud_in, cloud_out = odin1_cloud.relay_topics(ns, raw_topics)
        actions.append(Node(package='sentry_sim', executable='odin1_cloud_relay.py',
                            name='odin1_cloud_relay', output='screen',
                            parameters=[{'use_sim_time': True, 'input_topic': cloud_in,
                                         'output_topic': cloud_out}], **in_ns))

    # ---- controllers ------------------------------------------------------------------------
    swerve_params = dict(SWERVE_PARAMS, drive=drive, use_sim_time=True)
    if control_rate:
        swerve_params['rate'] = control_rate
    swerve_remaps = namespacing.remappings(ns, SWERVE_TOPICS)
    # ArcSim: the motor layer can take its velocity from somewhere other than /cmd_vel (the virtual
    # MCU behind the production chassis adapter, or the fault layer). Default: /cmd_vel, unchanged.
    chassis_cmd = lc['chassis_cmd_topic'].strip()
    if chassis_cmd and chassis_cmd != '/cmd_vel':
        if ns:
            raise RuntimeError('chassis_cmd_topic is not supported together with a namespace yet')
        swerve_remaps = swerve_remaps + [('/cmd_vel', chassis_cmd)]
        actions.append(LogInfo(msg=f'swerve_controller takes its velocity from {chassis_cmd}'))
    actions.append(Node(package='sentry_sim', executable='swerve_controller.py',
                        name='swerve_controller', output='screen',
                        parameters=[swerve_params],
                        remappings=swerve_remaps, **in_ns))
    # Autonomy uses Odin output -> production planar_robot_frame. Wheel odom
    # is a chassis diagnostic; no autonomy consumer reads its output.
    if not (autonomy and (lc['autonomy_profile'] == 'practice' or _as_bool(lc['behavior']))):
        actions.append(Node(package='sentry_sim', executable='wheel_odometry.py',
                            name='wheel_odometry', output='screen',
                            parameters=[dict(WHEEL_ODOM_PARAMS, drive=drive, use_sim_time=True)],
                            remappings=namespacing.remappings(ns, WHEEL_ODOM_TOPICS), **in_ns))

    # ---- chase camera: follow the robot from behind once it has spawned ---------------------
    if chase:
        actions.append(TimerAction(period=7.0, actions=[
            Node(package='sentry_sim', executable='chase_cam.py', name='chase_cam', output='screen',
                 arguments=['--target', entity])]))

    # ---- visualisation / tooling ------------------------------------------------------------
    if rviz:
        rviz_config = ('mapping.rviz' if _as_bool(lc['profile_mapping_only']) else
                       'navigation.rviz') if autonomy else 'sentry.rviz'
        rviz_path = os.path.join(pkg, 'rviz', rviz_config)
        source_layout = os.path.join('/arc/simulation/sentry_sim/rviz', rviz_config)
        if os.path.isfile(source_layout):
            rviz_path = source_layout
        if autonomy:
            with open(rviz_path) as f:
                rviz_text = f.read().replace('Fixed Frame: odom', 'Fixed Frame: map')
            with tempfile.NamedTemporaryFile(mode='w', suffix='.rviz', delete=False) as f:
                f.write(rviz_text)
                rviz_path = f.name
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            arguments=['-d', rviz_path],
                            parameters=[{'use_sim_time': True}],
                            remappings=namespacing.remappings(ns, RVIZ_TOPICS)))
    if foxglove:
        actions.append(Node(package='foxglove_bridge', executable='foxglove_bridge',
                            name='foxglove_bridge', output='screen',
                            parameters=[{'use_sim_time': True}]))
    if record:
        topics = list(BAG_TOPICS)
        if with_camera:
            topics += ['/camera/image', '/camera/camera_info']
        topics = [namespacing.topic(ns, t) for t in topics]
        actions.append(LogInfo(msg=f'recording bag to {bag_dir}'))
        actions.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '--use-sim-time', '-o', bag_dir] + topics,
                                      output='screen'))

    actions.append(LogInfo(msg=f'sentry_sim: world={world} drive={drive} start={start} pose=({x}, {y}, {yaw}) '
                               f'headless={headless} gui={gui} rviz={rviz} odin1={with_odin1} '
                               f'camera={with_camera} record={record} foxglove={foxglove} chase={chase} lite={lite} '
                               f'cad_visuals={cad_visuals} physics_step={physics_step or "world default"} '
                               f'real_time_factor={real_time_factor or "world default"} '
                               f'control_rate={control_rate or SWERVE_PARAMS["rate"]} standalone={standalone} '
                               f'namespace={ns or "none"}'))
    if not standalone:
        actions.append(LogInfo(msg='standalone:=false: this run owns no Gazebo world, robot spawn, '
                                   'robot_state_publisher, /clock, RViz or chase camera'))
    # Record every process this launch starts, then its descendants once Gazebo has spawned them.
    own_pids = set()

    def on_start(event, _context):
        own_pids.add(event.pid)
        _record_pids([event.pid])

    actions.append(RegisterEventHandler(OnProcessStart(on_start=on_start)))

    def on_shutdown(_event, _context):
        # The Gazebo server is a grandchild (launch -> ruby gz -> gz sim server). launch signals only its
        # direct children, so the server outlived every launch stopped by Ctrl+C or a timed run. Interrupt
        # this launch's own grandchildren now; a detached watchdog then sends SIGTERM at 4 s and SIGKILL at
        # 8 s to those same PIDs if they are still the same processes (headless Gazebo can hang on SIGINT).
        targets = [(pid, _start_time(pid)) for pid in _descendants(own_pids) - own_pids]
        targets = [(pid, start) for pid, start in targets if start is not None]
        for pid, _ in targets:
            try:
                os.kill(pid, 2)
            except OSError:
                pass
        if targets:
            subprocess.Popen([sys.executable, '-c', _WATCHDOG, repr(targets)], start_new_session=True,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    actions.append(RegisterEventHandler(OnShutdown(on_shutdown=on_shutdown)))
    for delay in (5.0, 15.0, 40.0):
        actions.append(TimerAction(period=delay, actions=[
            OpaqueFunction(function=lambda _context: _record_tree(own_pids) or [])]))
    return actions


def generate_launch_description():
    default_bag = os.path.join('~', 'sentry_bags',
                               datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    red_x, red_y, red_yaw = START_POSES['red']
    headless = LaunchConfiguration('headless')

    return LaunchDescription([
        DeclareLaunchArgument('autonomy_profile', default_value='validation',
                              description='practice: bounded clock and lean Nav2; validation: full configuration'),
        DeclareLaunchArgument('ros_clock_hz', default_value='',
                              description='ROS /clock rate in Hz (0: every Gazebo clock tick; empty: '
                                          'practice or Match Autonomy 100, otherwise every tick). Physics unchanged.'),
        DeclareLaunchArgument('profile_mapping_only', default_value='false',
                              description='Benchmark isolation only: omit navigation and mission nodes'),
        DeclareLaunchArgument('saved_map', default_value='',
                              description='paired Nav2 YAML for saved-map localization; empty maps live'),
        DeclareLaunchArgument('behavior', default_value='false',
                              description='run referee-driven production-review Sentry behavior'),
        DeclareLaunchArgument('behavior_tree', default_value='',
                              description='XML match strategy path; empty uses sentry_match.xml'),
        DeclareLaunchArgument('behavior_aim', default_value='true',
                              description='let behavior own its gimbal sweep; false when auto-aim owns Type C'),
        DeclareLaunchArgument('referee_sim', default_value='false',
                              description='run the Controls referee-state test source'),
        DeclareLaunchArgument('autonomy', default_value='false',
                              description='Production Jetson nodes with explicitly emulated Odin pose output'),
        DeclareLaunchArgument('world',
                              default_value=EnvironmentVariable('ARENA_VARIANT', default_value='arc_arena'),
                              description='world file in worlds/ without .sdf (default: $ARENA_VARIANT)'),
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
        DeclareLaunchArgument('with_camera', default_value='auto',
                              description='include the simulated camera: true | false | auto (true when the GUI runs)'),
        DeclareLaunchArgument('record', default_value='false',
                              description='ros2 bag record the contract topics'),
        DeclareLaunchArgument('bag_dir', default_value=default_bag,
                              description='bag output directory'),
        DeclareLaunchArgument('kill_stale', default_value='true',
                              description='pkill leftover gz sim / parameter_bridge first'),
        DeclareLaunchArgument('foxglove', default_value='false',
                              description='run foxglove_bridge'),
        DeclareLaunchArgument('chase', default_value='true',
                              description='third-person chase camera in the Gazebo GUI'),
        DeclareLaunchArgument('gz_resource_path', default_value='',
                              description="extra ':'-separated Gazebo resource directories"),
        DeclareLaunchArgument('shooter', default_value='false',
                              description='Enable the optional compiled RMOSS practice shooter'),
        DeclareLaunchArgument('aim_gimbal', default_value='false',
                              description='add the gimbal yaw joint and kinematic yaw/pitch (auto-aim sim)'),
        DeclareLaunchArgument('lite', default_value='auto',
                              description='lighter rendering for WSL2 (auto: GAZEBO_LITE=1); physics and sensors unchanged'),
        DeclareLaunchArgument('physics_step', default_value='',
                              description="physics step (s) applied after start; empty keeps the world's"),
        DeclareLaunchArgument('cad_visuals', default_value='auto',
                              description='CAD mesh visuals: auto (true iff meshes/cad/manifest.json exists) | true | false'),
        DeclareLaunchArgument('standalone', default_value='true',
                              description='true: own the Gazebo world, the spawn, robot_state_publisher, '
                                          '/clock, RViz and the chase camera; false: a master launch owns them'),
        DeclareLaunchArgument('enable_lidar', default_value='auto',
                              description='alias of with_odin1 (auto follows it); false leaves the Odin1 '
                                          'sensors out of the robot description'),
        DeclareLaunchArgument('enable_camera', default_value='auto',
                              description='alias of with_camera (auto follows it); false leaves the camera '
                                          'sensor out of the robot description'),
        DeclareLaunchArgument('enable_rviz', default_value='auto',
                              description='alias of rviz (auto follows it)'),
        DeclareLaunchArgument('control_rate', default_value='',
                              description='swerve_controller.py rate in Hz; empty keeps its 100 Hz. '
                                          'Does not change physics'),
        DeclareLaunchArgument('real_time_factor', default_value='',
                              description="Gazebo real-time factor (1.0 real time, 0 as fast as possible); "
                                          "empty keeps the world's"),
        DeclareLaunchArgument('chassis_cmd_topic', default_value='/cmd_vel',
                              description='ArcSim: the topic swerve_controller takes its velocity from'),
        DeclareLaunchArgument('raw_sensor_topics', default_value='',
                              description='ArcSim fault layer: comma-separated sensor topics to bridge '
                                          'under /arc/raw instead'),
        DeclareLaunchArgument('namespace', default_value='',
                              description="robot namespace ('' = none): this robot's ROS topics and nodes "
                                          'under /<namespace>, Gazebo model named <namespace>'),
        OpaqueFunction(function=launch_setup),
    ])
