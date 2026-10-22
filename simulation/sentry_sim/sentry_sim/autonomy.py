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


def actions(profile='validation'):
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import GroupAction, SetLaunchConfiguration, LogInfo, Shutdown
    from launch_ros.actions import Node

    root = Path(os.environ.get('CONTROLS_ODIN1_DIR', '/deps/controls_odin1_nav'))
    source = root / 'ros_ws/src/ultraviolet_odin1_nav'
    sys.path.insert(0, str(source / 'scripts'))
    from deployment_profile import load_deployment_profile
    profile = load_deployment_profile(root / 'config/deployments/shanghai_sentry.yaml')
    out = Path(tempfile.mkdtemp(prefix='arc-autonomy-'))

    def write(name, value):
        path = out / name
        path.write_text(yaml.safe_dump(simulation_time(value)))
        return str(path)

    mount = write('mount.yaml', profile.mount_overlay())
    occupancy = profile.octomap_overlay()
    occupancy['octomap_server']['ros__parameters']['frame_id'] = 'map'
    # The grid bounds include the robot start even before every cell is observed.
    occupancy['octomap_server']['ros__parameters'].update(min_x_size=12.0, min_y_size=8.0)
    occupancy_file = write('occupancy.yaml', occupancy)
    nav = yaml.safe_load((source / 'config/nav2_params.yaml').read_text())
    # Live mapping publishes incremental whole grids; retain the production planner
    # and its unknown-space policy. Only cleared cells are traversable.
    nav_file = write('nav2.yaml', nav)
    nav_overlay = write('nav2-profile.yaml', simulation_nav_overlay(profile))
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
            if name in excluded:
                return LogInfo(msg=f"ArcSim replaces production hardware action: {name}")
            kwargs['parameters'] = list(kwargs.get('parameters', [])) + [{'use_sim_time': True}]
            if name == 'behavior_server':
                kwargs['remappings'] = [('cmd_vel', 'cmd_vel_nav')]
            if name == 'bt_navigator':
                # The production validated goal relay already sends the action.
                # Nav2 also listens to goal_pose by default: avoid double goals.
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
    result += [
        # Production planar odometry is best-effort; Humble Nav2's
        # OdomSmoother requests middleware-default (reliable) delivery.
        # Standard serialized relay changes transport only, never pose/stamps.
        Node(package='topic_tools', executable='relay', name='nav_odometry_qos',
             output='screen', parameters=[{'use_sim_time': True,
                 'input_topic': '/robot/odometry', 'output_topic': '/arc/nav/odometry',
                 'qos_overrides./arc/nav/odometry.publisher.reliability': 'reliable'}]),
        Node(package='sentry_sim', executable='odin_output_emulator.py',
             name='simulated_odin_localization_output', output='screen',
             on_exit=Shutdown(reason='Simulated Odin output exited; autonomy cannot continue'),
             parameters=[{'use_sim_time': True}]),
        Node(package='ultraviolet_odin1_nav', executable='planar_robot_frame.py',
             name='planar_robot_frame', output='screen', parameters=[mount, {'use_sim_time': True}]),
        # Existing production operator goal interface. No mission goal dispatcher.
        Node(package='ultraviolet_odin1_nav', executable='foxglove_nav_goal.py',
             name='foxglove_nav_goal', output='screen', parameters=[{'use_sim_time': True}],
             remappings=[('/foxglove/goal_pose', '/goal_pose')]),
    ]
    if profile == 'validation':
        result.append(Node(package='ultraviolet_mission_manager', executable='mission_manager',
            name='mission_manager', output='screen',
            parameters=[str(Path(get_package_share_directory('ultraviolet_mission_manager')) /
                            'config/mission_manager.yaml'), {'use_sim_time': True, 'enabled': True}]))
    return [GroupAction(actions=result)]
