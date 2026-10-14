"""The ROS nodes that sit beside Isaac Sim, as they sit beside Gazebo.

    ros2 launch launch/companions.launch.py
    ros2 launch launch/companions.launch.py with_camera:=false

Needs ROS 2 Humble and a built controls_odin1_nav workspace (sentry_sim,
xacro, robot_state_publisher) sourced. Nothing here is Isaac-specific.

Isaac publishes only the bridge table in arc_isaac/ros/contract.py. The rest
of what sentry_sim/launch/sim.launch.py starts around Gazebo runs here,
unchanged, with use_sim_time:

    robot_state_publisher   every TF edge but odom -> base_footprint, from
                            sentry.urdf.xacro and /joint_states
    swerve_controller.py    /cmd_vel -> /swerve/<m>/{steer_vel,wheel}
    wheel_odometry.py       /joint_states -> /wheel_odom

The controller and odometry parameters are SWERVE_PARAMS and
WHEEL_ODOM_PARAMS in the installed sim.launch.py. They are read with `ast`,
not imported: importing that file would run a Gazebo launch module, and
copying the numbers would fork the tuning.
"""
import ast
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _sim_launch_dicts(path, names):
    """Top-level dict literals from sim.launch.py, by name."""
    with open(path, encoding='utf-8') as handle:
        tree = ast.parse(handle.read(), path)
    found = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 \
                and isinstance(node.targets[0], ast.Name) and node.targets[0].id in names:
            found[node.targets[0].id] = ast.literal_eval(node.value)
    missing = set(names) - set(found)
    if missing:
        raise RuntimeError(f'{sorted(missing)} not found in {path}')
    return found


def generate_launch_description():
    share = get_package_share_directory('sentry_sim')
    tuning = _sim_launch_dicts(os.path.join(share, 'launch', 'sim.launch.py'),
                               ('SWERVE_PARAMS', 'WHEEL_ODOM_PARAMS'))

    # Isaac's Sentry is the swerve model with the Odin1 and the camera fitted,
    # no CAD visuals and no gimbal yaw; describe the same robot.
    description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        os.path.join(share, 'urdf', 'sentry.urdf.xacro'),
        ' drive:=swerve with_odin1:=true cad_visuals:=false aim_gimbal:=false',
        ' with_camera:=', LaunchConfiguration('with_camera')]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('with_camera', default_value='true',
                              description='describe the gimbal camera links'),
        LogInfo(msg='Isaac companions: robot_state_publisher, swerve_controller, '
                    'wheel_odometry (use_sim_time)'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description, 'use_sim_time': True}]),
        Node(package='sentry_sim', executable='swerve_controller.py',
             name='swerve_controller', output='screen',
             parameters=[dict(tuning['SWERVE_PARAMS'], drive='swerve', use_sim_time=True)]),
        Node(package='sentry_sim', executable='wheel_odometry.py',
             name='wheel_odometry', output='screen',
             parameters=[dict(tuning['WHEEL_ODOM_PARAMS'], drive='swerve',
                              use_sim_time=True)]),
    ])
