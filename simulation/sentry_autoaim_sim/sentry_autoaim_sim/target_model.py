"""SDF for the target robot: a chassis box carrying one armor_plate (sentry_sim/models/armor_plate),
moved kinematically by three world joints.

world -(prismatic x)-> target_x -(prismatic y)-> target_y -(revolute z)-> body (chassis box + plate)

aim_target_driver.py commands the joints through gz JointPositionController in velocity mode, so the
target follows its trajectory exactly. The plate is the armor_plate model included on a fixed joint, its
front face PLATE_FACE_X ahead of the body origin, facing body +x. Its frame is CV_Detection's plate
convention (x right, y down, +z into the robot, corners at z=0), so it is mounted with roll -90 deg and
yaw = (direction of +z, here body -x = pi) - 90 deg: MOUNT_RPY = (-pi/2, 0, pi/2).

The plate is included from a per-colour copy made at launch (prepare_plate_model): the light bars take
the enemy colour, and the copy carries an OdometryPublisher that publishes the plate link's world pose
on PLATE_POSE_TOPIC (the ground-truth detector and the metrics read the plate pose from there). The
committed model in sentry_sim/models/armor_plate is not modified.
"""
import math
import os
import re
import xml.etree.ElementTree as ET

JOINT_TOPICS = {'x': '/aim_target/x_cmd', 'y': '/aim_target/y_cmd', 'yaw': '/aim_target/yaw_cmd'}
JOINT_STATE_TOPIC = '/aim_target/joint_states'
JOINT_NAMES = {'x': 'target_x_joint', 'y': 'target_y_joint', 'yaw': 'target_yaw_joint'}
PLATE_POSE_TOPIC = '/aim_target/plate_pose'

# Chassis box (m) and where the plate's front face sits in the body frame.
CHASSIS_SIZE = (0.40, 0.40, 0.15)
PLATE_FACE_X = CHASSIS_SIZE[0] / 2.0 + 0.012   # plate body (10 mm thick) sits proud of the chassis face
# Plate facing body +x: +z (into the robot) points along body -x (yaw pi), so yaw = pi - pi/2 = pi/2.
MOUNT_RPY = (-math.pi / 2.0, 0.0, math.pi / 2.0)

BAR_COLORS = {'red': '1 0.05 0.05', 'blue': '0 0.4 1'}


def plate_model_name(color, index=None):
    return f'armor_plate_{color}' if index is None else f'armor_plate_{color}_{index}'


def prepare_plate_model(source_dir, out_root, color, index=None, topic=PLATE_POSE_TOPIC,
                        physical=False):
    """Write <out_root>/armor_plate_<color>/ from the committed model: bar colour set to `color`, and an
    OdometryPublisher on the plate link publishing on `topic`. Returns out_root (add it to
    GZ_SIM_RESOURCE_PATH). With `index` the copy is armor_plate_<color>_<index>, one per plate of a
    robot with several (robot_model.py), each with its own pose topic."""
    if color not in BAR_COLORS:
        raise ValueError(f'color must be one of {", ".join(BAR_COLORS)}')
    with open(os.path.join(source_dir, 'model.sdf'), encoding='utf-8') as f:
        sdf = f.read()
    rgb = BAR_COLORS[color]

    def recolor(match):
        block = match.group(0)
        for tag in ('ambient', 'diffuse', 'emissive'):
            block = re.sub(rf'<{tag}>[^<]*</{tag}>', f'<{tag}>{rgb} 1</{tag}>', block)
        return block

    sdf = re.sub(r'<visual name="bar_(left|right)_v">.*?</visual>', recolor, sdf, flags=re.S)
    if physical:
        # RMOSS identifies armor by a target_collision on the named armor model.
        sdf = sdf.replace('name="plate_body_c"', 'name="target_collision"')
    else:
        sdf = re.sub(r'\s*<collision name="[^"]*">.*?</collision>', '', sdf, flags=re.S)
    name = plate_model_name(color, index)
    sdf = sdf.replace('<model name="armor_plate">', f'<model name="{name}">', 1)
    tf_topic = '/aim_target/plate_tf' if index is None else topic.rsplit('/', 1)[0] + '/tf'
    publisher = f'''
    <!-- Added at launch by sentry_autoaim_sim: world pose of the plate frame for the ground truth. -->
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>armor_plate</robot_base_frame>
      <odom_topic>{topic}</odom_topic>
      <tf_topic>{tf_topic}</tf_topic>
      <odom_publish_frequency>200</odom_publish_frequency>
      <dimensions>3</dimensions>
    </plugin>
  </model>'''
    sdf = sdf[:sdf.rindex('</model>')] + publisher.lstrip('\n') + sdf[sdf.rindex('</model>') + len('</model>'):]
    out_dir = os.path.join(out_root, name)
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'model.sdf'), 'w', encoding='utf-8') as f:
        f.write(sdf)
    with open(os.path.join(source_dir, 'model.config'), encoding='utf-8') as f:
        config = f.read().replace('<name>armor_plate</name>', f'<name>{name}</name>', 1)
    with open(os.path.join(out_dir, 'model.config'), 'w', encoding='utf-8') as f:
        f.write(config)
    return out_root


def light_bar_keypoints(model_sdf_path):
    """PnP keypoints of the plate, read from the model: the ends of each light bar's centre line on the
    front face (z = 0), in yolo_cpp make_armor_points() order: (-x,+y), (-x,-y), (+x,-y), (+x,+y)."""
    root = ET.parse(model_sdf_path).getroot()
    bars = {}
    for visual in root.iter('visual'):
        name = visual.get('name', '')
        if name in ('bar_left_v', 'bar_right_v'):
            x = float(visual.findtext('pose').split()[0])
            height = float(visual.find('geometry/box/size').text.split()[1])
            bars[name] = (x, height)
    (xl, hl), (xr, hr) = bars['bar_left_v'], bars['bar_right_v']
    return [(xl, hl / 2.0, 0.0), (xl, -hl / 2.0, 0.0), (xr, -hr / 2.0, 0.0), (xr, hr / 2.0, 0.0)]


def plate_body_size(model_sdf_path):
    """(width, height) of the plate body box (plate_body_v)."""
    root = ET.parse(model_sdf_path).getroot()
    for visual in root.iter('visual'):
        if visual.get('name') == 'plate_body_v':
            w, h, _ = map(float, visual.find('geometry/box/size').text.split())
            return w, h
    raise ValueError('plate_body_v not found')


def _inertial(mass=0.5):
    return (f'<inertial><mass>{mass}</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz>'
            '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')


# Velocity caps for the kinematic joints (m/s, rad/s): above every trajectory, low enough that a large
# position error (e.g. at spawn) cannot fling the plate link through the solver.
CMD_MAX = {'x': 5.0, 'y': 5.0, 'yaw': 30.0}


def _controller(axis, initial):
    return f'''
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>{JOINT_NAMES[axis]}</joint_name>
      <topic>{JOINT_TOPICS[axis]}</topic>
      <use_velocity_commands>true</use_velocity_commands>
      <cmd_max>{CMD_MAX[axis]}</cmd_max>
      <cmd_min>{-CMD_MAX[axis]}</cmd_min>
      <initial_position>{initial}</initial_position>
    </plugin>'''


def target_sdf(plate_height, x0=0.0, y0=0.0, yaw0=0.0, color='blue', name='aim_target'):
    """SDF string. `plate_height` is the world z of the plate centre; x0/y0/yaw0 the start state
    (yaw0 = direction the plate faces)."""
    sx, sy, sz = CHASSIS_SIZE
    roll, pitch, yaw = MOUNT_RPY
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <pose>0 0 {plate_height:.4f} 0 0 0</pose>
    <link name="target_x">{_inertial()}<gravity>false</gravity></link>
    <link name="target_y">{_inertial()}<gravity>false</gravity></link>
    <link name="body">
      {_inertial(2.0)}
      <gravity>false</gravity>
      <visual name="chassis">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material><ambient>0.2 0.2 0.22 1</ambient><diffuse>0.2 0.2 0.22 1</diffuse></material>
      </visual>
    </link>
    <include>
      <uri>model://{plate_model_name(color)}</uri>
      <name>armor_plate</name>
      <pose relative_to="body">{PLATE_FACE_X:.4f} 0 0 {roll:.6f} {pitch:.6f} {yaw:.6f}</pose>
    </include>
    <joint name="plate_mount" type="fixed">
      <parent>body</parent><child>armor_plate::plate_link</child>
    </joint>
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


# ---- optional Gazebo camera (camera_mode:=gazebo) ------------------------------------------------------
CAMERA_GZ_TOPIC = '/aim_camera/image'
CAMERA_FRAME = 'aim_camera_link'            # x forward, z up (Gazebo camera convention)
CAMERA_OPTICAL_FRAME = 'camera_optical_frame'  # CV_Detection camera_frame_id: z forward, x right, y down
NEAR_CLIP_M = 0.35


def camera_sdf(position, yaw, intrinsics, rate=30.0, name='aim_camera'):
    """Static model with one camera sensor at `position` looking along world yaw, image size and lens from
    the camera_intrinsics block. Image and camera_info carry frame_id CAMERA_OPTICAL_FRAME."""
    x, y, z = position
    hfov = intrinsics.hfov()
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.6f}</pose>
    <link name="{CAMERA_FRAME}">
      <sensor name="aim_camera" type="camera">
        <always_on>true</always_on>
        <update_rate>{rate}</update_rate>
        <topic>{CAMERA_GZ_TOPIC}</topic>
        <gz_frame_id>{CAMERA_OPTICAL_FRAME}</gz_frame_id>
        <camera>
          <horizontal_fov>{hfov:.6f}</horizontal_fov>
          <image><width>{intrinsics.width}</width><height>{intrinsics.height}</height><format>R8G8B8</format></image>
          <!-- The Sentry's camera mount (sentry_sim pitch_to_camera, 0.05 m ahead of the pitch axis) is
               surrounded by CAD gimbal parts: about half the image hits them within 0.17 m. The near plane at
               0.35 m stops the robot's own body from filling the image; nothing in the arena is closer. -->
          <clip><near>{NEAR_CLIP_M}</near><far>30</far></clip>
          <lens>
            <intrinsics>
              <fx>{intrinsics.fx}</fx><fy>{intrinsics.fy}</fy><cx>{intrinsics.cx}</cx><cy>{intrinsics.cy}</cy><s>0</s>
            </intrinsics>
          </lens>
        </camera>
      </sensor>
    </link>
  </model>
</sdf>
'''
