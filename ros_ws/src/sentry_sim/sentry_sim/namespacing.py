"""The robot namespace of one sim.launch.py run: groundwork for several robots in one world.

namespace:='' (the default) changes nothing: every name is exactly as before. namespace:=red_sentry
moves this robot's ROS side under /red_sentry:

  ROS topics     the bridge's per-robot topics become /red_sentry/<name> (/red_sentry/odin1/cloud_raw,
                 /red_sentry/robot/odometry, /red_sentry/cmd_vel, ...). GLOBAL_TOPICS stay shared.
  ROS nodes      robot_state_publisher, the bridge, swerve_controller and wheel_odometry run in the
                 namespace; their absolute topic names are remapped into it.
  Gazebo entity  the robot is spawned under the namespace's name instead of "sentry".

Not yet, and needed before two robots share a world: the Gazebo-side topic names in the robot
description and the TF frame prefixes (<namespace>/base_footprint, ...). Until then a namespaced robot
publishes the same Gazebo topics and frame names as an unnamespaced one, so a world holds one robot.

Pure Python, no ROS imports, so test/test_namespacing.py runs anywhere.
"""
import re

# A namespace is one ROS name segment: red_sentry, blue_sentry_2. A leading or trailing / is dropped.
_SEGMENT = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')

# Topics every robot in a world shares (/clock is simulation time; /tf and /tf_static are the one TF
# tree, where frames, not topics, tell robots apart).
GLOBAL_TOPICS = ('/clock', '/tf', '/tf_static')

# The model name sim.launch.py has always given the robot in Gazebo.
DEFAULT_ENTITY = 'sentry'


def validate(namespace):
    """'' or the namespace without slashes. Raises ValueError for anything that is not one ROS name
    segment."""
    text = str(namespace or '').strip().strip('/')
    if text and not _SEGMENT.match(text):
        raise ValueError(f'namespace:={namespace} must be one ROS name segment (letters, digits and _, '
                         'starting with a letter), for example red_sentry')
    return text


def topic(namespace, name, global_topics=GLOBAL_TOPICS):
    """The absolute topic `name` as this robot sees it: unchanged without a namespace or for a
    shared topic, else /<namespace><name>."""
    if not namespace or name in global_topics:
        return name
    if not name.startswith('/'):
        raise ValueError(f'expected an absolute topic name, got {name!r}')
    return f'/{namespace}{name}'


def remappings(namespace, names, global_topics=GLOBAL_TOPICS):
    """(from, to) remap rules that move a node's absolute topic names into the namespace. Empty
    without a namespace, so an unnamespaced node gets no remap at all."""
    if not namespace:
        return []
    return [(name, topic(namespace, name, global_topics)) for name in names
            if name not in global_topics]


def bridge_entries(entries, namespace, global_topics=GLOBAL_TOPICS):
    """A ros_gz_bridge config (list of entries) with each per-robot ros_topic_name moved into the
    namespace. gz_topic_name is left alone: the Gazebo side is not namespaced yet."""
    if not namespace:
        return [dict(e) for e in entries]
    out = []
    for entry in entries:
        entry = dict(entry)
        name = entry.get('ros_topic_name')
        if name:
            entry['ros_topic_name'] = topic(namespace, name, global_topics)
        out.append(entry)
    return out


def entity_name(namespace):
    """The Gazebo model name of the robot: the namespace, or "sentry" without one."""
    return namespace or DEFAULT_ENTITY
