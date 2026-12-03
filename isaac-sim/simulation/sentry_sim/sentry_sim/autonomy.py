"""Simulation device substitutions for the pinned production launch descriptions.

Production sources are loaded unchanged. Only hardware acquisition / saved Odin
map loading are omitted. Their output is explicitly emulated, while the real
cloud processors, OctoMap and Nav2 actions run in this same launch/world.
"""
import importlib.util
import math
import os
from pathlib import Path
import sys
import tempfile

import yaml

from sentry_sim.health import SENTRY_MAX_HP, VALIDATION_MINIMUM_HP


def load_module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def simulation_time(value):
    if isinstance(value, dict):
        return {k: True if k == 'use_sim_time' else simulation_time(v)
                for k, v in value.items()}
    if isinstance(value, list):
        return [simulation_time(v) for v in value]
    return value


# The simulated Sentry is the 0.58 m square of urdf/sentry_dims.xacro. The pinned Controls
# profile plans for a 0.5334 m circle with 0.65 m inflation, which closes the lanes of the
# simulated arenas (a 0.8 m gap is narrower than any circle round the body). Costmaps and
# collision zones are built for the square itself, so the planner uses its 0.29 m half
# width. Inflation and the stop margin never exceed the profile's. Every other Nav2
# parameter is the profile's, unchanged.
SIM_FOOTPRINT_HALF_M = 0.29
SIM_FOOTPRINT_RADIUS_M = round(math.hypot(SIM_FOOTPRINT_HALF_M, SIM_FOOTPRINT_HALF_M), 2)   # corners
SIM_INFLATION_RADIUS_M = 0.33
SIM_STOP_MARGIN_M = 0.04
SIM_FOOTPRINT_PADDING_M = 0.0   # the body itself is the limit; nothing is added round it
COLLISION_ZONES = ('stop_zone', 'slowdown_zone', 'approach_zone')


def simulation_footprint():
    h = SIM_FOOTPRINT_HALF_M
    return [[h, h], [-h, h], [-h, -h], [h, -h]]


def simulation_nav_overlay(profile):
    """The Controls profile's Nav2 overlay with the simulated robot's footprint."""
    overlay = profile.nav2_overlay()
    robot, nav2 = profile.data['robot'], profile.data['nav2']
    footprint, inflation = robot['footprint_m'], nav2['inflation_radius_m']
    margin, padding = nav2['collision_stop_margin_m'], robot['footprint_padding_m']
    if max(math.hypot(x, y) for x, y in footprint) <= SIM_FOOTPRINT_RADIUS_M:
        return overlay  # the profile already fits the simulated body
    robot['footprint_m'] = simulation_footprint()
    nav2['inflation_radius_m'] = min(inflation, SIM_INFLATION_RADIUS_M)
    nav2['collision_stop_margin_m'] = min(margin, SIM_STOP_MARGIN_M)
    robot['footprint_padding_m'] = min(padding, SIM_FOOTPRINT_PADDING_M)
    try:
        sized = profile.nav2_overlay()
    finally:
        robot['footprint_m'], nav2['inflation_radius_m'] = footprint, inflation
        nav2['collision_stop_margin_m'], robot['footprint_padding_m'] = margin, padding
    for name in ('local_costmap', 'global_costmap'):
        if name not in overlay:
            continue
        params = overlay[name][name]['ros__parameters']
        source = sized[name][name]['ros__parameters']
        params['footprint'] = source['footprint']
        params['footprint_padding'] = source['footprint_padding']
        params['inflation_layer']['inflation_radius'] = (
            source['inflation_layer']['inflation_radius'])
    monitor = overlay.get('collision_monitor', {}).get('ros__parameters', {})
    for zone in COLLISION_ZONES:
        if zone in monitor:
            monitor[zone]['points'] = (
                sized['collision_monitor']['ros__parameters'][zone]['points'])
    return overlay


def referee_actions(root=None):
    """The Controls referee-state test source used by every Battle mode."""
    from launch_ros.actions import Node
    root = Path(root or os.environ.get('CONTROLS_ODIN1_DIR', '/deps/controls_odin1_nav'))
    return [Node(package='ultraviolet_referee_sim', executable='fake_referee',
        name='fake_referee', output='screen', parameters=[
            str(root / 'ros_ws/src/ultraviolet_referee_sim/config/idle.yaml'),
            # This is an injected test-state heartbeat, not a simulated sensor.
            # Its consumers expire receipt using monotonic wall time. Publishing
            # on sim time made healthy state go stale whenever RTF fell below 1/3.
            {'use_sim_time': False, 'publish_rate_hz': 5.0,
             'robot_id': 7, 'current_hp': SENTRY_MAX_HP, 'stage_remain_time': 180}])]


SAVED_MAP_EXCLUDED = {'odin1_localization_rviz'}
MAPPING_EXCLUDED = {'map_cloud_recorder', 'odin1_mapping_rviz'}


def actions(profile='validation', mapping_only=False, behavior=False, behavior_aim=True,
            referee=False, behavior_tree='', saved_map=''):
    if saved_map and mapping_only:
        raise ValueError('profile_mapping_only and saved_map cannot be combined')
    if saved_map and not os.path.isabs(saved_map):
        raise ValueError('saved_map must be an absolute path: ' + saved_map)
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import (DeclareLaunchArgument, GroupAction, LogInfo,
                                SetLaunchConfiguration, Shutdown)
    from launch_ros.actions import Node

    root = Path(os.environ.get('CONTROLS_ODIN1_DIR', '/deps/controls_odin1_nav'))
    source = root / 'ros_ws/src/ultraviolet_odin1_nav'
    sys.path.insert(0, str(source / 'scripts'))
    from deployment_profile import load_deployment_profile
    deployment = load_deployment_profile(root / 'config/deployments/shanghai_sentry.yaml')
    out = Path(tempfile.mkdtemp(prefix='arc-autonomy-'))

    def write(name, value):
        path = out / name
        path.write_text(yaml.safe_dump(simulation_time(value)))
        return str(path)

    mount = write('mount.yaml', deployment.mount_overlay())
    occupancy = deployment.octomap_overlay()
    occupancy['octomap_server']['ros__parameters']['frame_id'] = 'map'
    # The grid bounds include the robot start even before every cell is observed.
    occupancy['octomap_server']['ros__parameters'].update(min_x_size=12.0, min_y_size=8.0)
    occupancy_file = write('occupancy.yaml', occupancy)
    nav = yaml.safe_load((source / 'config/nav2_params.yaml').read_text())
    # Live mapping publishes incremental whole grids; retain the production planner
    # and its unknown-space policy. Only cleared cells are traversable.
    nav_file = write('nav2.yaml', nav)
    nav_overlay = write('nav2-profile.yaml', simulation_nav_overlay(deployment))
    config = dict(params_file=nav_file, profile_params=nav_overlay,
                  mount_config=mount, occupancy_config=occupancy_file,
                  enable_chassis='false', visualize='false', foxglove='false')
    if saved_map:
        config['map_yaml'] = saved_map
    result = [SetLaunchConfiguration(k, v) for k, v in config.items()]

    def production_nodes(filename, excluded):
        module = load_module(source / 'launch' / filename, 'arc_' + filename.replace('.', '_'))
        # Decorate the public Node constructor used by the production launch.
        # No source patching, private launch attributes, or copied node lists.
        def sim_node(**kwargs):
            name = kwargs.get('name')
            if name in excluded:
                return LogInfo(msg=f"ArcSim replaces production hardware action: {name}")
            kwargs['parameters'] = list(kwargs.get('parameters', [])) + [{'use_sim_time': True}]
            if name == 'behavior_server':
                kwargs['remappings'] = [('cmd_vel', 'cmd_vel_nav')]
            if name == 'bt_navigator':
                # The validated goal relay already sends the action. Avoid Nav2's
                # default goal_pose subscription dispatching the same goal twice.
                kwargs['remappings'] = list(kwargs.get('remappings', [])) + [
                    ('goal_pose', '/arc/nav/native_goal_pose')]
            if filename == 'odin1_navigation.launch.py':
                kwargs['remappings'] = list(kwargs.get('remappings', [])) + [
                    ('/robot/odometry', '/arc/nav/odometry')]
            return Node(**kwargs)
        module.Node = sim_node
        entities = module.generate_launch_description().entities
        # Every other launch argument keeps the production default (for example
        # cpp_nodes), so a new Controls argument needs no ArcSim change.
        defaults = [SetLaunchConfiguration(a.name, a.default_value) for a in entities
                    if isinstance(a, DeclareLaunchArgument) and a.default_value is not None
                    and a.name not in config]
        return defaults + [a for a in entities if isinstance(a, Node)]

    # The physical mapping run does not start Nav2 or its live-obstacle path.
    # Those production nodes belong to navigation, after the map is saved.
    if not mapping_only:
        result += production_nodes('odin1_navigation.launch.py', {'mcu_velocity_adapter'})
    if saved_map:
        result += production_nodes('odin1_localization.launch.py', SAVED_MAP_EXCLUDED)
    else:
        result += production_nodes('odin1_mapping.launch.py', MAPPING_EXCLUDED)
        # Keep the physical mapping interface intact. ArcSim's existing UI and
        # live-navigation consumers use /map, so alias the same grid there.
        result.append(Node(package='topic_tools', executable='relay',
            name='mapping_map_alias', output='screen', parameters=[{
                'use_sim_time': True, 'input_topic': '/mapping/occupancy',
                'output_topic': '/map'}]))
    def optional_node(**kwargs):
        if ((mapping_only and kwargs.get('name') in ('nav_odometry_qos', 'foxglove_nav_goal'))
                or (behavior and kwargs.get('name') == 'foxglove_nav_goal')):
            return LogInfo(msg='ArcSim omits optional goal/odometry relay: ' + kwargs['name'])
        return Node(**kwargs)

    result += [
        # Production planar odometry is best-effort; Humble Nav2's
        # OdomSmoother requests middleware-default (reliable) delivery.
        # Standard serialized relay changes transport only, never pose/stamps.
        optional_node(package='topic_tools', executable='relay', name='nav_odometry_qos',
             output='screen', parameters=[{'use_sim_time': True,
                 'input_topic': '/robot/odometry', 'output_topic': '/arc/nav/odometry',
                 'qos_overrides./arc/nav/odometry.publisher.reliability': 'reliable'}]),
        optional_node(package='sentry_sim', executable='odin_output_emulator.py',
             name='simulated_odin_localization_output', output='screen',
             on_exit=Shutdown(reason='Simulated Odin output exited; autonomy cannot continue'),
             parameters=[{'use_sim_time': True, 'saved_map': saved_map,
                 'simulated_odin_map': (str(Path(saved_map).with_name('sim_odin_map.json'))
                                        if saved_map else '')}]),
        # odin1_bringup.launch.py's choice: the C++ node unless cpp_nodes is false.
        optional_node(package='ultraviolet_odin1_nav',
             executable=('planar_robot_frame' if (source / 'src/planar_robot_frame.cpp').is_file()
                         else 'planar_robot_frame.py'),
             name='planar_robot_frame', output='screen', parameters=[mount, {'use_sim_time': True}]),
        # The operator relay runs in Navigation mode only. In Match Autonomy
        # the XML executor owns all Navigate/Spin requests.
        optional_node(package='ultraviolet_odin1_nav', executable='foxglove_nav_goal.py',
             name='foxglove_nav_goal', output='screen', parameters=[{'use_sim_time': True}],
             remappings=[('/foxglove/goal_pose', '/goal_pose')]),
    ]
    if profile == 'validation' and not behavior and not mapping_only:
        result.append(Node(package='ultraviolet_mission_manager', executable='mission_manager',
            name='mission_manager', output='screen', parameters=[
                str(Path(get_package_share_directory('ultraviolet_mission_manager')) /
                    'config/mission_manager.yaml'),
                {'use_sim_time': True, 'enabled': True, 'minimum_hp': VALIDATION_MINIMUM_HP}]))
    if (behavior or referee) and not mapping_only:
        # Reuse Controls' state-only test source. It rejects duplicate publishers.
        result += referee_actions(root)
    if behavior and not mapping_only:
        sentry_share = Path(get_package_share_directory('sentry_sim'))
        aim_share = Path(get_package_share_directory('sentry_autoaim_sim'))
        typec = str(aim_share / 'config/typec_sentry.yaml')
        from sentry_sim.strategy_config import resolve_tree
        source_tree = Path(behavior_tree) if behavior_tree else sentry_share / 'behavior_trees/sentry_match.xml'
        behavior_source = str(source_tree) + ' (simulation defaults)'
        goals = deployment.data['mission']['goals']
        behavior_config = resolve_tree(source_tree, goals, out / 'sentry_match.xml')
        if behavior_config != source_tree:
            behavior_source = str(root / 'config/deployments/shanghai_sentry.yaml')
        result += [
            Node(package='sentry_sim', executable='sentry_tree',
                 name='sentry_behavior', output='screen', parameters=[{
                     'tree_file': str(behavior_config),
                     'config_source': behavior_source,
                     # Simulation only: rule boxes may be replaced while it runs.
                     'allow_live_reload': True,
                     'publish_aim': behavior_aim, 'use_sim_time': True}],
                 on_exit=Shutdown(reason='Sentry XML tree stopped')),
        ]
        if behavior_aim:
            # Real Jetson bridge -> virtual Type C -> Gazebo gimbal joints.
            result += [
            Node(package='sentry_autoaim_sim', executable='typec_gimbal_emulator.py',
                 name='typec_gimbal_emulator', output='screen', parameters=[typec, {
                     'mode': 'tracking', 'transport': 'serial',
                     'serial_port': '/tmp/arc_typec', 'use_sim_time': True}]),
            Node(package='yolo_cpp', executable='stm32_serial_bridge',
                 name='stm32_serial_bridge_node', output='screen', parameters=[typec, {
                     'serial_port': '/tmp/arc_typec', 'transmit_enable': True,
                     'receive_enable': True, 'command_output_mode': 'absolute',
                     'runtime_log_dir': '/tmp/arc-behavior-serial', 'use_sim_time': True}]),
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 name='behavior_gimbal_bridge', output='screen', parameters=[{
                     'config_file': str(aim_share / 'config/autoaim_bridge.yaml'),
                     'use_sim_time': True}]),
            ]
    return [GroupAction(actions=result)]
