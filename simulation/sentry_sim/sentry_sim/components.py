"""Which pieces a sim.launch.py run owns, and which sensors it builds, resolved in one place.

sim.launch.py passes its launch arguments to `resolve` and acts on the flags it returns. Keeping the
resolution here, with no launch imports, means the rules are unit-tested without ROS or Gazebo
(test/test_components.py) and that each default lives in exactly one place.

Two groups of flags come back:

shared singletons   gz_server, spawn, robot_state_publisher, rviz, chase, kill_stale, bridge_clock
                    One Gazebo world, one robot_description, one /clock publisher and one RViz per
                    machine. `standalone=False` says another launch (a future master launch) owns
                    them, so this run must not start them.
sensors / display   lidar, camera, gui, headless, lite
                    Per-robot choices. `standalone` never changes these: a composed run keeps the
                    same sensors as a standalone one.

The enable_* arguments are aliases of the older with_* / rviz names, so both spellings work and
neither carries its own default: 'auto' (the default) follows the older argument, and an explicit
true/false wins.
"""

TRUE_WORDS = ('true', '1', 'yes', 'on')
AUTO_WORDS = ('auto', '')
# Returned by resolve(); sim.launch.py reads these names.
SINGLETONS = ('gz_server', 'spawn', 'robot_state_publisher', 'rviz', 'chase', 'kill_stale', 'bridge_clock')
SENSORS = ('lidar', 'camera', 'gui', 'headless', 'lite')


def as_bool(value):
    return str(value).strip().lower() in TRUE_WORDS


def is_auto(value):
    return str(value).strip().lower() in AUTO_WORDS


def alias(alias_value, base_value):
    """An enable_* alias: 'auto' follows the older argument, anything else is explicit."""
    return as_bool(base_value) if is_auto(alias_value) else as_bool(alias_value)


def resolve(standalone='true', headless='false', gui='true', rviz='true', with_odin1='true',
            with_camera='auto', lite='auto', chase='true', kill_stale='true', enable_lidar='auto',
            enable_camera='auto', enable_rviz='auto', lite_env=False):
    """Flags for one sim.launch.py run. Values are the launch arguments as strings ('auto' allowed
    where the argument documents it); `lite_env` is True when the environment has GAZEBO_LITE=1."""
    alone = as_bool(standalone)
    headless_on = as_bool(headless)
    gui_on = as_bool(gui) and not headless_on
    lite_on = lite_env if is_auto(lite) else as_bool(lite)
    # Lite rendering drops RViz and, unless asked for explicitly, the robot camera.
    camera_on = (gui_on and not lite_on) if is_auto(with_camera) else as_bool(with_camera)
    camera_on = alias(enable_camera, camera_on)
    lidar_on = alias(enable_lidar, with_odin1)
    rviz_on = alias(enable_rviz, rviz) and not headless_on and not lite_on
    return {
        'gz_server': alone,
        'spawn': alone,
        'robot_state_publisher': alone,
        'rviz': rviz_on and alone,
        'chase': as_bool(chase) and gui_on and alone,
        'kill_stale': as_bool(kill_stale) and alone,
        # The bridge carries /clock. Only the launch that owns the Gazebo world publishes it, so a
        # composed run bridges everything else and leaves /clock to the master.
        'bridge_clock': alone,
        'lidar': lidar_on,
        'camera': camera_on,
        'gui': gui_on,
        'headless': headless_on,
        'lite': lite_on,
    }


def bridge_entries_without_clock(entries):
    """config/gazebo_bridge.yaml entries with the /clock entry removed (bridge_clock=False)."""
    return [e for e in entries if e.get('ros_topic_name') != '/clock']
