"""Bridge the existing Gazebo sources to the Part 2 ROS interface."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('sentry_sim'), 'config', 'gazebo_bridge.yaml')
    return LaunchDescription([
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='parameter_bridge', output='screen',
             parameters=[{'config_file': config, 'use_sim_time': True}]),
    ])
