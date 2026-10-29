"""Simulation device substitutions for the pinned production launch descriptions.

Production sources are loaded unchanged. Only hardware acquisition / saved Odin
map loading are omitted. Their output is explicitly emulated, while the real
cloud processors, OctoMap and Nav2 actions run in this same launch/world.
"""
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import tempfile

import yaml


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


def simulation_nav_overlay(profile):
    overlay = profile.nav2_overlay()
    for name in ('local_costmap', 'global_costmap'):
        params = overlay[name][name]['ros__parameters']
        # Bound the padded footprint, then leave a 10 cm cost gradient beyond
        # it. The deployment's 22 cm inflation is inside its 42 cm footprint.
        radius = max(math.hypot(x, y) for x, y in json.loads(params['footprint']))
        radius += math.sqrt(2) * params['footprint_padding'] + 0.10
        layer = params['inflation_layer']
        layer['inflation_radius'] = max(layer['inflation_radius'], radius)
    return overlay


def referee_actions(root=None):
    """The Controls referee-state test source used by every Battle mode."""
    from launch_ros.actions import Node
    root = Path(root or os.environ.get('CONTROLS_ODIN1_DIR', '/deps/controls_odin1_nav'))
    return [Node(package='ultraviolet_referee_sim', executable='fake_referee',
        name='fake_referee', output='screen', parameters=[
            str(root / 'ros_ws/src/ultraviolet_referee_sim/config/idle.yaml'),
            {'use_sim_time': True, 'robot_id': 7, 'current_hp': 400,
             'stage_remain_time': 180}])]


def actions(profile='validation', mapping_only=False, behavior=False, behavior_aim=True,
            referee=False):
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import GroupAction, SetLaunchConfiguration, LogInfo, Shutdown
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
    result = [SetLaunchConfiguration(k, v) for k, v in config.items()]

    def production_nodes(filename, excluded):
        module = load_module(source / 'launch' / filename, 'arc_' + filename.replace('.', '_'))
        # Decorate the public Node constructor used by the production launch.
        # No source patching, private launch attributes, or copied node lists.
        def sim_node(**kwargs):
            name = kwargs.get('name')
            if name in excluded or (mapping_only and filename == 'odin1_navigation.launch.py'
                                    and name not in ('obstacle_cloud_filter', 'odin_cloud_restamper')):
                return LogInfo(msg=f"ArcSim replaces production hardware action: {name}")
            kwargs['parameters'] = list(kwargs.get('parameters', [])) + [{'use_sim_time': True}]
            if name == 'behavior_server':
                kwargs['remappings'] = [('cmd_vel', 'cmd_vel_nav')]
            if name == 'bt_navigator':
                # The validated goal relay already sends the action. Avoid Nav2's
                # default goal_pose subscription dispatching the same goal twice.
                kwargs['remappings'] = list(kwargs.get('remappings', [])) + [
                    ('goal_pose', '/arc/nav/native_goal_pose')]
            if name == 'mapping_occupancy_relay':
                kwargs['remappings'] = [('/mapping/occupancy', '/map')]
            if filename == 'odin1_navigation.launch.py':
                kwargs['remappings'] = list(kwargs.get('remappings', [])) + [
                    ('/robot/odometry', '/arc/nav/odometry')]
            return Node(**kwargs)
        module.Node = sim_node
        return [a for a in module.generate_launch_description().entities if isinstance(a, Node)]

    result += production_nodes('odin1_navigation.launch.py', {'mcu_velocity_adapter'})
    result += production_nodes('odin1_mapping.launch.py', {'map_cloud_recorder', 'odin1_mapping_rviz'})
    def optional_node(**kwargs):
        if mapping_only and kwargs.get('name') in ('nav_odometry_qos', 'foxglove_nav_goal'):
            return LogInfo(msg='Profiling mapping only: omitted ' + kwargs['name'])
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
             parameters=[{'use_sim_time': True}]),
        optional_node(package='ultraviolet_odin1_nav', executable='planar_robot_frame.py',
             name='planar_robot_frame', output='screen', parameters=[mount, {'use_sim_time': True}]),
        # Practice has no mission-to-navigation dispatcher. Referee test inputs
        # below do not authorize or select navigation goals.
        # Existing production operator goal interface. No mission goal dispatcher.
        optional_node(package='ultraviolet_odin1_nav', executable='foxglove_nav_goal.py',
             name='foxglove_nav_goal', output='screen', parameters=[{'use_sim_time': True}],
             remappings=[('/foxglove/goal_pose', '/goal_pose')]),
    ]
    if profile == 'validation' and not behavior and not mapping_only:
        result.append(Node(package='ultraviolet_mission_manager', executable='mission_manager',
            name='mission_manager', output='screen', parameters=[
                str(Path(get_package_share_directory('ultraviolet_mission_manager')) /
                    'config/mission_manager.yaml'),
                {'use_sim_time': True, 'enabled': True}]))
    if (behavior or referee) and not mapping_only:
        # Reuse Controls' state-only test source. It rejects duplicate publishers.
        result += referee_actions(root)
    if behavior and not mapping_only:
        sentry_share = Path(get_package_share_directory('sentry_sim'))
        aim_share = Path(get_package_share_directory('sentry_autoaim_sim'))
        mission_share = Path(get_package_share_directory('ultraviolet_mission_manager'))
        typec = str(aim_share / 'config/typec_sentry.yaml')
        behavior_config = sentry_share / 'config/sentry_behavior.yaml'
        behavior_source = str(behavior_config) + ' (ArcSim fallback; production review required)'
        goals = deployment.data['mission']['goals']
        required = {'red_home', 'blue_home', 'objective'}
        if required <= set(goals):
            base = yaml.safe_load(behavior_config.read_text())
            def pose(goal):
                return {'x': goal['x_m'], 'y': goal['y_m'],
                        'yaw': math.radians(goal['yaw_deg'])}
            patrol_names = sorted(name for name in goals if name.startswith('patrol_'))
            base['patrol'] = [pose(goals[name]) for name in patrol_names] or [pose(goals['objective'])]
            base['homes'] = {'red': pose(goals['red_home']), 'blue': pose(goals['blue_home'])}
            behavior_config = Path(write('behavior.yaml', base))
            behavior_source = str(root / 'config/deployments/shanghai_sentry.yaml')
        result += [
            Node(package='ultraviolet_mission_manager', executable='mission_manager',
                 name='mission_manager', output='screen', parameters=[
                     str(mission_share / 'config/mission_manager.yaml'),
                     {'enabled': True, 'use_sim_time': True}]),
            Node(package='sentry_sim', executable='sentry_behavior.py',
                 name='sentry_behavior', output='screen', parameters=[{
                     'config_file': str(behavior_config),
                     'config_source': behavior_source,
                     'team': 'red', 'publish_aim': behavior_aim, 'use_sim_time': True}],
                 on_exit=Shutdown(reason='Sentry behavior stopped')),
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
