"""Bridge the existing Gazebo sources to the Part 2 ROS interface.

  config  the ros_gz_bridge topic map to load   (config/gazebo_bridge.yaml)
          sim.launch.py passes a copy without /clock when standalone:=false, so only the launch that
          owns the Gazebo world publishes simulated time.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('sentry_sim'), 'config', 'gazebo_bridge.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='ros_gz_bridge topic map (YAML)'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='parameter_bridge', output='screen',
             parameters=[{'config_file': LaunchConfiguration('config'), 'use_sim_time': True}]),
    ])
