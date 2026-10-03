"""SDF for the target robot: a body with armor plates, moved kinematically by three world joints.

world -(prismatic x)-> target_x -(prismatic y)-> target_y -(revolute z)-> body (+ plates)

aim_target_driver.py commands the joints through gz JointPositionController in velocity mode, so the
target follows its trajectory exactly. The plates have no collision geometry; the detector and the
metrics compute their poses from the same TargetGeometry, so what Gazebo shows is the ground truth.
"""
import math

JOINT_TOPICS = {'x': '/aim_target/x_cmd', 'y': '/aim_target/y_cmd', 'yaw': '/aim_target/yaw_cmd'}
JOINT_STATE_TOPIC = '/aim_target/joint_states'
JOINT_NAMES = {'x': 'target_x_joint', 'y': 'target_y_joint', 'yaw': 'target_yaw_joint'}

_LIGHT_BAR = {'red': '1 0.1 0.1 1', 'blue': '0.1 0.3 1 1'}


def _inertial(mass=0.5):
    return (f'<inertial><mass>{mass}</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz>'
            '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')


def _controller(axis, initial):
    return f'''
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>{JOINT_NAMES[axis]}</joint_name>
      <topic>{JOINT_TOPICS[axis]}</topic>
      <use_velocity_commands>true</use_velocity_commands>
      <cmd_max>1000</cmd_max>
      <cmd_min>-1000</cmd_min>
      <initial_position>{initial}</initial_position>
    </plugin>'''


def target_sdf(geometry, height, x0=0.0, y0=0.0, yaw0=0.0, color='blue', name='aim_target'):
    """SDF string. `height` is the world z of the plate-ring centre; x0/y0/yaw0 the start state."""
    plates = []
    for i in range(geometry.count):
        angle = 2.0 * math.pi * i / geometry.count
        radius = geometry.radius_b if i % 2 else geometry.radius_a
        dz = geometry.height_offset_b if i % 2 else 0.0
        # Box: thickness along the normal (local x), width along y, height along z, leaned back by tilt.
        pose = (f'{radius * math.cos(angle):.5f} {radius * math.sin(angle):.5f} {dz:.5f} '
                f'0 {-geometry.tilt:.5f} {angle:.5f}')
        bar = _LIGHT_BAR.get(color, _LIGHT_BAR['blue'])
        plates.append(f'''
      <visual name="plate_{i}">
        <pose>{pose}</pose>
        <geometry><box><size>0.01 {geometry.width:.4f} {geometry.height:.4f}</size></box></geometry>
        <material><ambient>0.85 0.85 0.85 1</ambient><diffuse>0.85 0.85 0.85 1</diffuse></material>
      </visual>
      <visual name="plate_{i}_bars">
        <pose>{pose}</pose>
        <geometry><box><size>0.012 {geometry.width + 0.03:.4f} {geometry.height * 0.35:.4f}</size></box></geometry>
        <material><ambient>{bar}</ambient><diffuse>{bar}</diffuse><emissive>{bar}</emissive></material>
      </visual>''')
    body_radius = max(0.05, min(geometry.radius_a, geometry.radius_b) - 0.03)
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <pose>0 0 {height:.4f} 0 0 0</pose>
    <link name="target_x">{_inertial()}<gravity>false</gravity></link>
    <link name="target_y">{_inertial()}<gravity>false</gravity></link>
    <link name="body">
      {_inertial(2.0)}
      <gravity>false</gravity>
      <visual name="chassis">
        <geometry><cylinder><radius>{body_radius:.3f}</radius><length>0.12</length></cylinder></geometry>
        <material><ambient>0.2 0.2 0.22 1</ambient><diffuse>0.2 0.2 0.22 1</diffuse></material>
      </visual>{''.join(plates)}
    </link>
    <joint name="{JOINT_NAMES['x']}" type="prismatic">
      <parent>world</parent><child>target_x</child>
      <axis><xyz>1 0 0</xyz><limit><lower>-100</lower><upper>100</upper></limit></axis>
    </joint>
    <joint name="{JOINT_NAMES['y']}" type="prismatic">
      <parent>target_x</parent><child>target_y</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-100</lower><upper>100</upper></limit></axis>
    </joint>
    <joint name="{JOINT_NAMES['yaw']}" type="revolute">
      <parent>target_y</parent><child>body</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e9</lower><upper>1e9</upper></limit></axis>
    </joint>{_controller('x', x0)}{_controller('y', y0)}{_controller('yaw', yaw0)}
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>{JOINT_STATE_TOPIC}</topic>
      <update_rate>200</update_rate>
    </plugin>
  </model>
</sdf>
'''
