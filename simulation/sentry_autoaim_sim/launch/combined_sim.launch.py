"""The Sentry nav sim and the auto-aim sim in one launch: one Gazebo world, one Sentry, one Gazebo partition.

  ros2 launch sentry_autoaim_sim combined_sim.launch.py                    # GUI, RViz: Odin1 cloud + aim arrows
  ros2 launch sentry_autoaim_sim combined_sim.launch.py headless:=true
  ros2 launch sentry_autoaim_sim combined_sim.launch.py gimbal_mode:=fixed  # the fixed-camera evaluation mode
  ros2 launch sentry_autoaim_sim combined_sim.launch.py start:=red trajectory:=strafe
  ./scripts/run-autoaim.sh run --combined [ARGS]     native (build first: ./scripts/run-autoaim.sh build)
  ./scripts/run-sim.sh combined [ARGS]               Docker, in the ultraviolet-sentry-sim container

It is autoaim_sim.launch.py with the defaults of a robot that drives and aims at once.
autoaim_sim.launch.py already includes sentry_sim's sim.launch.py, so this one run has:

  the nav sim    Gazebo (arc_arena by default), the Sentry with the Odin1 lidar and IMU, /clock,
                 /odin1/cloud_raw, /odin1/imu, /robot/odometry, /joint_states, /tf, /cmd_vel into the
                 swerve controller: everything ./scripts/run-sim.sh sim provides
  robot 2        target:=robot (robot_model.py): a solid opponent with four armor plates, which walls and
                 the Sentry block, driven by aim_target_driver.py (scripts/run-sim.sh control: I/J/K/L
                 moves it, U/O turns it, the arrow keys spin it). Its plates are what the auto-aim sees.
  the auto-aim   robot 2's driver, /sim/armor_truth, the ground-truth detector, CV_Detection's
                 tracker, processor and solver (aim_solution), the Type C gimbal emulator
                 (gimbal/attitude), the metrics (/aim/*) and the truth evaluation

Defaults that differ from autoaim_sim.launch.py:
  target [robot]  robot 2 instead of the single armor plate; target:=plate brings the plate back
  gimbal_mode [tracking]  the Sentry's own gimbal aims: a gimbal yaw joint and the Type C emulation. The
                 Sentry can drive while it aims (./scripts/run-sim.sh drive, or run-autoaim.sh drive); the
                 gimbal holds its world heading. With it, pitch_link hangs under gimbal_yaw_link in TF.
                 gimbal_mode:=fixed keeps the fixed camera at camera_pose (the robot's camera mount at
                 spawn), which the rendered aim camera (camera_mode:=gazebo, detection_source:=rendered)
                 needs; there the gimbal does not move.
  with_camera [auto]  the robot's operator camera (/camera/image), as sim.launch.py: on with the GUI,
                 off headless or lite
  rviz_config [combined]  rviz/combined.rviz: the auto-aim view plus the Odin1 cloud and the odometry

Every other argument is autoaim_sim.launch.py's, with its default, and goes straight through: world,
start (auto: the auto-aim layout with the target 2 m ahead; red | blue | custom: the nav spawns),
trajectory, team, headless, rviz, lite, namespace, the sim.launch.py options and the rest. See
autoaim_sim.launch.py's docstring.

Gazebo partition: GZ_PARTITION if set, else autoaim_<ROS_DOMAIN_ID>, as autoaim_sim.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# The only defaults that differ from autoaim_sim.launch.py.
COMBINED_DEFAULTS = {
    'target': 'robot',
    'gimbal_mode': 'tracking',
    'with_camera': 'auto',
    'rviz_config': 'combined',
}


def generate_launch_description():
    autoaim = os.path.join(get_package_share_directory('sentry_autoaim_sim'), 'launch', 'autoaim_sim.launch.py')
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value) for name, value in COMBINED_DEFAULTS.items()]
        + [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(autoaim),
            launch_arguments={name: LaunchConfiguration(name) for name in COMBINED_DEFAULTS}.items())])
