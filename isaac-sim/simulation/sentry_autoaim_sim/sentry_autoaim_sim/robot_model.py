"""SDF for robot 2: a solid, sensor-free opponent with four armor plates (target:=robot).

world -(prismatic x)-> target_x -(prismatic y)-> target_y -(revolute z)-> body (chassis + 4 plates)

The same world-anchored chain as the single-plate target (target_model.py), so height, roll and pitch
are held exactly and the driver can move it in world x/y while it spins. What differs:

  solid     the body has a collision box, so the arena walls and the Sentry block it. The joints are
            driven by gz JointController in velocity mode (/aim_target/{x,y,yaw}_vel) with finite effort
            limits: DART applies a joint's effort limit to its velocity command, so a wall always wins,
            a standing Sentry (about 190 N of tyre grip) is not pushed by EFFORT_N, and a driving Sentry
            can push robot 2. aim_target_driver.py (target:=robot) closes the loop on
            /aim_target/joint_states.
  plates    four armor_plate copies (prepare_robot_plates), one per side, laid out like
            geometry.TargetGeometry and CV_Detection's robot estimator: front-face centres
            ARMOR_RADIUS_M from the spin axis (robot_estimator.armor_radius_m), leaning back
            PLATE_TILT_RAD, all at the plate height. Each copy publishes its own world pose on
            plate_topics()[i] for the ground truth.
  pose      the model sits at (x0, y0, plate height) with world-aligned axes and the body carries yaw0,
            so every joint starts at 0: world x = x0 + joint x, y = y0 + joint y, yaw = yaw0 + joint yaw.

It cannot climb: the body runs at a fixed height, so ramps and decks stop it like walls.
"""
import math

from sentry_autoaim_sim.geometry import TargetGeometry
from sentry_autoaim_sim.target_model import (JOINT_NAMES, JOINT_STATE_TOPIC, _inertial,
                                             plate_model_name, prepare_plate_model)

PLATE_COUNT = 4
ARMOR_RADIUS_M = 0.26                     # CV_Detection aim_params.yaml robot_estimator.armor_radius_m
PLATE_TILT_RAD = math.radians(15.0)       # geometry.TargetGeometry's default lean
CHASSIS_VISUAL = (0.46, 0.46, 0.15)
COLLISION_BOX = (0.40, 0.40, 0.22)        # inside the armor faces at radius 0.26 m
COLLISION_BOTTOM_Z = 0.04                 # world z of the collision box bottom: clear of the 7 mm tiles
FRICTION = 0.3                            # low, so a spinning robot 2 slides along a wall
BODY_MASS_KG = 6.0
EFFORT_N = 100.0                          # x / y joint effort limit
EFFORT_NM = 30.0                          # yaw joint effort limit
VEL_TOPICS = {'x': '/aim_target/x_vel', 'y': '/aim_target/y_vel', 'yaw': '/aim_target/yaw_vel'}
ROBOT_NAME = 'opponent'


def plate_topics(count=PLATE_COUNT):
    """World pose topic of each plate (nav_msgs/Odometry from Gazebo, 200 Hz)."""
    return [f'/aim_target/plate_{i}/pose' for i in range(count)]


def plate_mounts(count=PLATE_COUNT, radius=ARMOR_RADIUS_M, tilt=PLATE_TILT_RAD):
    """Pose of each plate frame in the body frame, (x, y, z, roll, pitch, yaw) for SDF: the frames of
    geometry.TargetGeometry at yaw 0, so the plates and the geometry the tests and the tracker assume are
    the same thing."""
    mounts = []
    for plate in TargetGeometry(count=count, radius_a=radius, radius_b=radius, tilt=tilt).plates(
            0.0, 0.0, 0.0, 0.0):
        r = plate.rotation
        roll = math.atan2(r[2, 1], r[2, 2])
        pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
        yaw = math.atan2(r[1, 0], r[0, 0])
        mounts.append((*(float(v) for v in plate.center), roll, pitch, yaw))
    return mounts


def prepare_robot_plates(source_dir, out_root, color, count=PLATE_COUNT):
    """Per-plate copies armor_plate_<color>_<i>, each publishing its pose on plate_topics()[i]."""
    for index, topic in enumerate(plate_topics(count)):
        prepare_plate_model(source_dir, out_root, color, index=index, topic=topic, physical=True)
    return out_root


def _box_inertial(mass, size):
    sx, sy, sz = size
    return (f'<inertial><mass>{mass}</mass><inertia>'
            f'<ixx>{mass * (sy * sy + sz * sz) / 12.0:.5f}</ixx>'
            f'<iyy>{mass * (sx * sx + sz * sz) / 12.0:.5f}</iyy>'
            f'<izz>{mass * (sx * sx + sy * sy) / 12.0:.5f}</izz>'
            '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')


def _velocity_controller(axis):
    return f'''
    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>{JOINT_NAMES[axis]}</joint_name>
      <topic>{VEL_TOPICS[axis]}</topic>
    </plugin>'''


def robot_sdf(plate_height, x0=0.0, y0=0.0, yaw0=0.0, color='blue', name=ROBOT_NAME, count=PLATE_COUNT):
    """SDF string. `plate_height` is the world z of the plate centres (the body origin); x0/y0/yaw0 the
    start pose (yaw0 = direction plate 0 faces)."""
    vx, vy, vz = CHASSIS_VISUAL
    cx, cy, cz = COLLISION_BOX
    collision_z = COLLISION_BOTTOM_Z + cz / 2.0 - plate_height
    visual_z = COLLISION_BOTTOM_Z + vz / 2.0 - plate_height
    plates = ''
    for index, (x, y, z, roll, pitch, yaw) in enumerate(plate_mounts(count)):
        plates += f'''
    <include>
      <uri>model://{plate_model_name(color, index)}</uri>
      <name>armor_plate_{index}</name>
      <pose relative_to="body">{x:.4f} {y:.4f} {z:.4f} {roll:.6f} {pitch:.6f} {yaw:.6f}</pose>
    </include>
    <joint name="plate_mount_{index}" type="fixed">
      <parent>body</parent><child>armor_plate_{index}::plate_link</child>
    </joint>'''
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <pose>{x0:.4f} {y0:.4f} {plate_height:.4f} 0 0 0</pose>
    <link name="target_x">{_inertial()}<gravity>false</gravity></link>
    <link name="target_y">{_inertial()}<gravity>false</gravity></link>
    <link name="body">
      <pose>0 0 0 0 0 {yaw0:.6f}</pose>
      {_box_inertial(BODY_MASS_KG, COLLISION_BOX)}
      <gravity>false</gravity>
      <collision name="body_collision">
        <pose>0 0 {collision_z:.4f} 0 0 0</pose>
        <geometry><box><size>{cx} {cy} {cz}</size></box></geometry>
        <surface><friction><ode><mu>{FRICTION}</mu><mu2>{FRICTION}</mu2></ode></friction></surface>
      </collision>
      <visual name="chassis">
        <pose>0 0 {visual_z:.4f} 0 0 0</pose>
        <geometry><box><size>{vx} {vy} {vz}</size></box></geometry>
        <material><ambient>0.2 0.2 0.22 1</ambient><diffuse>0.2 0.2 0.22 1</diffuse></material>
      </visual>
      <visual name="top">
        <pose>0 0 {visual_z + vz / 2.0 + 0.06:.4f} 0 0 0</pose>
        <geometry><box><size>0.24 0.24 0.12</size></box></geometry>
        <material><ambient>0.3 0.3 0.32 1</ambient><diffuse>0.3 0.3 0.32 1</diffuse></material>
      </visual>
    </link>{plates}
    <joint name="{JOINT_NAMES['x']}" type="prismatic">
      <parent>world</parent><child>target_x</child>
      <axis><xyz>1 0 0</xyz><limit><lower>-100</lower><upper>100</upper><effort>{EFFORT_N}</effort></limit></axis>
    </joint>
    <joint name="{JOINT_NAMES['y']}" type="prismatic">
      <parent>target_x</parent><child>target_y</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-100</lower><upper>100</upper><effort>{EFFORT_N}</effort></limit></axis>
    </joint>
    <joint name="{JOINT_NAMES['yaw']}" type="revolute">
      <parent>target_y</parent><child>body</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e9</lower><upper>1e9</upper><effort>{EFFORT_NM}</effort></limit></axis>
    </joint>{_velocity_controller('x')}{_velocity_controller('y')}{_velocity_controller('yaw')}
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>{JOINT_STATE_TOPIC}</topic>
      <update_rate>200</update_rate>
    </plugin>
  </model>
</sdf>
'''
