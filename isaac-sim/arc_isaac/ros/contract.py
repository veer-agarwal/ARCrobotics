"""The ROS interface Isaac Sim must present to match the Gazebo simulation.

This is data, not behaviour. Plain Python, importable anywhere.

The Gazebo simulation meets the robot stack at one table,
`sentry_sim/config/gazebo_bridge.yaml`. Everything upstream of it is
simulator; everything downstream (`swerve_controller.py`, `wheel_odometry.py`,
`robot_state_publisher`, Nav2, the checkers) is plain ROS. Isaac reproduces
the table at the same boundary, so those nodes run unchanged.

Note that `/cmd_vel` is absent on purpose. Gazebo never receives it:
`swerve_controller.py` turns it into the per-joint rates below.

`tests/unit/test_contract.py` checks every row against the live
`gazebo_bridge.yaml`, so a change on the Gazebo side fails here.

`status` records what this repository implements today: 'todo', 'done', or
'verified' once the Gazebo checker for that row has passed against Isaac.
"""
from collections import namedtuple

Topic = namedtuple('Topic', 'name type direction frame rate_hz status')

MODULES = ('fl', 'fr', 'rl', 'rr')
ROS_DISTRO = 'humble'
ROS_DOMAIN_ID = 42

# direction is from Isaac's point of view.
TOPICS = tuple(
    [Topic(f'/swerve/{m}/steer_vel', 'std_msgs/msg/Float64', 'subscribe',
           None, None, 'todo') for m in MODULES]
    + [Topic(f'/swerve/{m}/wheel', 'std_msgs/msg/Float64', 'subscribe',
             None, None, 'todo') for m in MODULES]
    + [
        Topic('/gimbal/pitch_cmd', 'std_msgs/msg/Float64', 'subscribe',
              None, None, 'todo'),
        Topic('/clock', 'rosgraph_msgs/msg/Clock', 'publish',
              None, None, 'todo'),
        Topic('/joint_states', 'sensor_msgs/msg/JointState', 'publish',
              None, 100.0, 'todo'),
        Topic('/robot/odometry', 'nav_msgs/msg/Odometry', 'publish',
              'odom', 50.0, 'todo'),
        Topic('/tf', 'tf2_msgs/msg/TFMessage', 'publish',
              'odom', 50.0, 'todo'),
        Topic('/odin1/cloud_raw', 'sensor_msgs/msg/PointCloud2', 'publish',
              'lidar', 15.0, 'todo'),
        Topic('/odin1/imu', 'sensor_msgs/msg/Imu', 'publish',
              'imu', 200.0, 'todo'),
        Topic('/camera/image', 'sensor_msgs/msg/Image', 'publish',
              'camera_optical', 30.0, 'todo'),
        Topic('/camera/camera_info', 'sensor_msgs/msg/CameraInfo', 'publish',
              'camera_optical', 30.0, 'todo'),
    ])

# Isaac publishes only this TF edge. robot_state_publisher publishes the rest
# from the same xacro and /joint_states, so the tree matches by construction.
ISAAC_TF_EDGES = (('odom', 'base_footprint'),)

# The whole tree smoke_check.py expects, for reference and for the parity tier.
EXPECTED_TF_EDGES = (
    ('odom', 'base_footprint'),
    ('base_footprint', 'turret_link'),
    ('turret_link', 'pitch_link'),
    ('turret_link', 'odin1_link'),
    ('odin1_link', 'lidar'),
    ('odin1_link', 'imu'),
)

# Rates smoke_check.py measures against /clock, +/-15 %.
SMOKE_RATES = {t.name: t.rate_hz for t in TOPICS
               if t.name in ('/odin1/cloud_raw', '/odin1/imu',
                             '/robot/odometry', '/joint_states')}

# Odin1 model, from sentry_sim/urdf/odin1.urdf.xacro.
ODIN1 = {
    'horizontal_fov_deg': 120.0,
    'vertical_fov_deg': 90.0,
    'angular_resolution_deg': 0.5,
    'horizontal_samples': 240,
    'vertical_samples': 180,
    'min_range_m': 0.20,
    'max_range_m': 30.0,
    'range_noise_stddev_m': 0.03,
}

BRIDGE_DIRECTION = {'publish': 'GZ_TO_ROS', 'subscribe': 'ROS_TO_GZ'}


def by_name():
    return {t.name: t for t in TOPICS}
