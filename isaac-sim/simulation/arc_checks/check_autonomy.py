#!/usr/bin/env python3
"""Live acceptance of real Jetson consumers, with explicit ideal Odin emulation."""
import json
import argparse
import math
from pathlib import Path as FilePath
import time
import urllib.request

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from sentry_sim.health import SENTRY_MAX_HP
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, Bool
from cv_auto_aim_interfaces.msg import GimbalAttitude
from rm_decision_interfaces.msg import GameStatus, RobotStatus
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from lifecycle_msgs.srv import GetState


def load_saved_map(path):
    """Read map_saver's binary PGM as nav2_map_server publishes it."""
    import yaml
    meta = yaml.safe_load(FilePath(path).read_text())
    image = FilePath(meta['image'])
    image = image if image.is_absolute() else FilePath(path).parent / image
    raw = image.read_bytes()
    fields, index = [], 0
    while len(fields) < 4:
        while raw[index:index + 1].isspace():
            index += 1
        if raw[index:index + 1] == b'#':
            index = raw.index(b'\n', index) + 1
            continue
        end = index
        while not raw[end:end + 1].isspace():
            end += 1
        fields.append(raw[index:end])
        index = end
    assert fields[0] == b'P5', 'saved map image is not a binary PGM'
    width, height, maxval = (int(field) for field in fields[1:])
    pixels = raw[index + 1:index + 1 + width * height]
    assert len(pixels) == width * height, 'truncated PGM'
    negate = int(meta.get('negate', 0))
    free, occupied = float(meta['free_thresh']), float(meta['occupied_thresh'])
    data = []
    for row in range(height - 1, -1, -1):
        for value in pixels[row * width:(row + 1) * width]:
            shade = value / maxval if negate else (maxval - value) / maxval
            data.append(100 if shade > occupied else 0 if shade < free else -1)
    return dict(width=width, height=height, resolution=float(meta['resolution']),
                origin=[float(v) for v in meta['origin']], data=data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', help='Persist sensor and costmap evidence before shutdown')
    parser.add_argument('--profile', choices=['practice', 'validation'], default='validation')
    parser.add_argument('--controls-sha')
    parser.add_argument('--max-linear-speed', type=float)
    parser.add_argument('--behavior', action='store_true')
    parser.add_argument('--saved-map', default='')
    parser.add_argument('--expected-start-x', type=float, default=-1.8)
    parser.add_argument('--expected-start-y', type=float, default=-1.5)
    parser.add_argument('--wall-scale', type=float, default=1.0,
                        help='wall-clock ceiling of each wait, as a multiple of its sim-time budget '
                             '(a Mac runs well below real time)')
    args = parser.parse_args()
    saved = load_saved_map(args.saved_map) if args.saved_map else None
    profile = 'validation' if args.behavior else args.profile
    rclpy.init()
    node = Node('arc_autonomy_acceptance', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    latest, counts, trajectory, map_trajectory, paths, parents, conflicts = {}, {}, [], [], [], {}, []
    peak_commands = {}
    def receive(topic, msg):
        latest[topic] = msg
        counts[topic] = counts.get(topic, 0) + 1
        if isinstance(msg, Twist):
            peak_commands[topic] = max(peak_commands.get(topic, 0), math.hypot(msg.linear.x, msg.linear.y))
        if topic == '/robot/odometry':
            p = msg.pose.pose.position
            trajectory.append((p.x, p.y))
        if topic == '/plan':
            paths.append([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        if topic in ('/tf', '/tf_static'):
            for t in msg.transforms:
                old = parents.setdefault(t.child_frame_id, t.header.frame_id)
                if old != t.header.frame_id:
                    conflicts.append((t.child_frame_id, old, t.header.frame_id))
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topics = {'/game_status': GameStatus, '/robot_status': RobotStatus, '/robot/odometry': Odometry, '/arc/nav/odometry': Odometry, '/odin1/odometry_highfreq': Odometry,
              '/odin1/cloud_raw': PointCloud2, '/mapping/cloud_filtered': PointCloud2,
              '/odin1/cloud_obstacles': PointCloud2, '/odin1/cloud_clearing': PointCloud2,
              '/odin1/cloud_obstacles_host_time': PointCloud2, '/map': OccupancyGrid,
              '/cmd_vel_nav': Twist, '/cmd_vel_smoothed': Twist, '/cmd_vel': Twist,
              '/mcu/cmd_vel_echo': Twist, '/mcu/bridge_healthy': Bool,
              '/arc/vmcu/cmd_vel': Twist, '/mission/state': String,
              '/odin1/localization_source': String, '/plan': Path,
              '/global_costmap/costmap': OccupancyGrid, '/local_costmap/costmap': OccupancyGrid,
              '/navigate_to_pose/_action/status': GoalStatusArray,
              '/behavior/state': String, '/gimbal/attitude': GimbalAttitude,
              '/tf': TFMessage, '/tf_static': TFMessage}
    subs = [node.create_subscription(kind, topic, lambda m, t=topic: receive(t, m),
            retained if topic in ('/map', '/global_costmap/costmap', '/local_costmap/costmap',
                                  '/mission/state', '/odin1/localization_source', '/tf_static',
                                  '/navigate_to_pose/_action/status') else qos_profile_sensor_data)
            for topic, kind in topics.items()]
    tf = Buffer()
    listener = TransformListener(tf, node)
    snapshot_index = 0
    def snapshot(*, final=False):
        nonlocal snapshot_index
        if not args.output_dir:
            return
        folder = FilePath(args.output_dir) / f'{snapshot_index:03d}'
        folder.mkdir(parents=True, exist_ok=True)
        snapshot_index += 1
        positions = map_trajectory or trajectory
        evidence = {'simulation_time': node.get_clock().now().nanoseconds * 1e-9,
                    'position': positions[-1] if positions else None,
                    'plans_received': len(paths), 'stream_counts': counts,
                    'peak_commands': peak_commands, 'tf_parents': parents,
                    'transforms': {}, 'grids': {}, 'clouds': {}}
        # Histories grow throughout a run. Store them once at shutdown instead
        # of copying every earlier sample into every five-second snapshot.
        if final:
            evidence.update(trajectory=trajectory, plans=paths)
        for topic, msg in latest.items():
            if isinstance(msg, OccupancyGrid):
                p, q = msg.info.origin.position, msg.info.origin.orientation
                evidence['grids'][topic] = dict(frame=msg.header.frame_id,
                    resolution=msg.info.resolution, width=msg.info.width, height=msg.info.height,
                    origin=[p.x, p.y, p.z, q.x, q.y, q.z, q.w], data=list(msg.data))
            elif isinstance(msg, PointCloud2) and topic in (
                    '/odin1/cloud_obstacles_host_time', '/mapping/cloud_filtered'):
                filename = topic.strip('/').replace('/', '_') + '.bin'
                (folder / filename).write_bytes(bytes(msg.data))
                evidence['clouds'][topic] = dict(file=filename, frame=msg.header.frame_id,
                    stamp=[msg.header.stamp.sec, msg.header.stamp.nanosec],
                    width=msg.width, height=msg.height, point_step=msg.point_step,
                    row_step=msg.row_step, is_bigendian=msg.is_bigendian,
                    fields=[dict(name=f.name, offset=f.offset, datatype=f.datatype, count=f.count)
                            for f in msg.fields])
        for frame in ('base_footprint', 'turret_link', 'imu', 'lidar'):
            try:
                transform = tf.lookup_transform('map', frame, Time()).transform
                p, q = transform.translation, transform.rotation
                evidence['transforms'][frame] = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
            except Exception as error:
                evidence['transforms'][frame] = str(error)
        (folder / 'snapshot.json').write_text(json.dumps(evidence))
    # Wall-time cadence also captures evidence if simulation time stalls.
    next_snapshot = time.monotonic() + 5
    def sim_now():
        return node.get_clock().now().nanoseconds * 1e-9

    def wait(predicate, seconds, reason):
        # The budget is simulation time, so a host below real time is not
        # failed for being slow; the wall-clock ceiling still catches a stalled
        # simulation. At real time (--wall-scale 1) this is the old behaviour.
        nonlocal next_snapshot
        scaled = args.wall_scale > 1.0
        wall_end = time.monotonic() + seconds * (args.wall_scale if scaled else 1.0)
        sim_end = None  # set once /clock has been seen
        while time.monotonic() < wall_end:
            if scaled:
                now = sim_now()
                if sim_end is None and now > 0:
                    sim_end = now + seconds
                if sim_end is not None and now >= sim_end:
                    break
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                position = tf.lookup_transform('map', 'base_footprint', Time()).transform.translation
                point = (position.x, position.y)
                if not map_trajectory or point != map_trajectory[-1]:
                    map_trajectory.append(point)
            except Exception:
                pass
            if time.monotonic() >= next_snapshot:
                snapshot()
                next_snapshot = time.monotonic() + 5
            if predicate():
                return
        raise AssertionError(reason)
    def lifecycle(name):
        client = node.create_client(GetState, name + '/get_state')
        assert client.wait_for_service(timeout_sec=10), name
        future = client.call_async(GetState.Request())
        wait(future.done, 10, name + ' state request timeout')
        assert future.result().current_state.id == 3, name + ' is not active'
        node.destroy_client(client)
    direct_client = direct_handle = None
    def post_goal(x, y):
        nonlocal direct_client, direct_handle
        if saved:
            direct_client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
            assert direct_client.wait_for_server(timeout_sec=10), 'NavigateToPose action is unavailable'
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.w = 1.0
            future = direct_client.send_goal_async(goal)
            wait(future.done, 10, 'NavigateToPose goal response timed out')
            direct_handle = future.result()
            assert direct_handle.accepted, 'Production Nav2 rejected the saved-map goal'
            return
        data = json.dumps({'x': x, 'y': y, 'yaw': 0}).encode()
        request = urllib.request.Request('http://127.0.0.1:8767/goal', data=data,
                                         headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(request, timeout=3) as response:
            assert json.load(response)['ok']
    report = {'localization': 'SIMULATED ODIN1 OUTPUT; physical estimator absent',
              'lidar': 'Ideal range baseline (noise sigma 0 m); noisy-sensor robustness unverified',
              'passed': False}
    try:
        required = {'/robot/odometry', '/arc/nav/odometry', '/odin1/odometry_highfreq', '/odin1/cloud_raw',
                    '/map', '/odin1/cloud_obstacles',
                    '/odin1/cloud_clearing', '/odin1/cloud_obstacles_host_time',
                    '/odin1/localization_source', '/mcu/bridge_healthy'}
        if not saved:
            required.add('/mapping/cloud_filtered')
        if profile == 'validation':
            required.add('/mission/state')
        wait(lambda: required <= latest.keys(), 90, 'Missing streams: ' + str(required - latest.keys()))
        assert 'SIMULATED' in latest['/odin1/localization_source'].data
        if saved:
            wait(lambda: 'LOCALIZED:' in latest['/odin1/localization_source'].data, 20,
                 'Simulated Odin did not relocalize: ' + latest['/odin1/localization_source'].data)
        if not saved:
            with urllib.request.urlopen('http://127.0.0.1:8767/state', timeout=3) as response:
                dashboard = json.load(response)
            assert dashboard['autonomy']['enabled'] and dashboard['autonomy']['map_cells'] > 0
        if profile == 'validation':
            jpeg = b''
            def camera_ready():
                nonlocal jpeg
                try:
                    with urllib.request.urlopen('http://127.0.0.1:8767/camera.jpg', timeout=3) as response:
                        jpeg = response.read()
                    return jpeg[:2] == bytes([255, 216]) and len(jpeg) > 1000
                except Exception:
                    return False
            # A GPU host serves the first frame within a second. A Mac renders the
            # camera on the CPU, and each try can spend up to 3 s on the request.
            wait(camera_ready, 30, 'No live robot POV')
        def referee(command, topic, field, expected_value):
            accepted = False
            deadline = time.monotonic() + 5
            while not accepted and time.monotonic() < deadline:
                request = urllib.request.Request('http://127.0.0.1:8767/referee',
                    data=json.dumps(command).encode(), headers={'Content-Type': 'application/json'})
                try:
                    with urllib.request.urlopen(request, timeout=3) as response:
                        accepted = bool(json.load(response)['ok'])
                except Exception:
                    rclpy.spin_once(node, timeout_sec=0.1)
            assert accepted, 'Dashboard rejected referee command: ' + str(command)
            wait(lambda: getattr(latest[topic], field) == expected_value, 5,
                 'Referee command not published: ' + field)
        if args.behavior:
            wait(lambda: '/game_status' in latest and '/robot_status' in latest, 10,
                 'No referee test source')
            for topic in ('/game_status', '/robot_status'):
                sources = node.get_publishers_info_by_topic(topic)
                assert len(sources) == 1 and sources[0].node_name == 'fake_referee', sources
        assert latest['/mcu/bridge_healthy'].data

        def graph():
            return dict(node.get_node_names_and_namespaces())
        # Discovery tells this node about the others one by one. The goal relay publishes
        # nothing this check reads, so it can show up a moment after the streams do.
        if not args.behavior:
            wait(lambda: 'foxglove_nav_goal' in graph(), 15, 'The operator goal relay is not running')
        nodes = graph()
        live_mapping = {'mapping_cloud_filter', 'octomap_server', 'mapping_occupancy_relay'}
        expected = {'planar_robot_frame', 'obstacle_cloud_filter', 'odin_cloud_restamper',
                    'mcu_velocity_adapter'}
        if saved:
            expected |= {'localization_map_server', 'localization_map_lifecycle_manager'}
            assert not live_mapping & nodes.keys(), ('Live OctoMap is running during navigation',
                                                     live_mapping & nodes.keys())
        else:
            expected |= live_mapping
        assert expected <= nodes.keys(), expected - nodes.keys()
        expected_behavior = {'sentry_behavior', 'fake_referee',
                             'typec_gimbal_emulator', 'stm32_serial_bridge_node',
                             'behavior_gimbal_bridge'}
        if args.behavior:
            assert expected_behavior <= nodes.keys(), expected_behavior - nodes.keys()
            assert 'mission_manager' not in nodes, 'Legacy policy competes with the XML tree'
            assert 'foxglove_nav_goal' not in nodes, 'Manual goals compete with the XML tree'
        else:
            assert 'foxglove_nav_goal' in nodes
            behavior_only = expected_behavior - {'mission_manager'}
            assert not behavior_only & nodes.keys(), 'Behavior nodes are running in Nav2-only mode'
            if profile == 'validation':
                assert 'mission_manager' in nodes, 'Validation mission manager is not running'
            else:
                assert 'mission_manager' not in nodes, 'Practice mission manager is running'
        if profile == 'practice' or args.behavior:
            assert 'wheel_odometry' not in nodes, 'Unused wheel odometry is running'
        else:
            assert 'wheel_odometry' in nodes, 'Validation wheel diagnostic is not running'
        if profile == 'practice':
            assert 'arc_clock_throttle' in nodes, 'Practice clock throttle is not running'
        for name in ('controller_server', 'planner_server', 'bt_navigator',
                     'velocity_smoother', 'collision_monitor'):
            lifecycle('/' + name)
        if saved:
            lifecycle('/localization_map_server')
            publishers = {entry.node_name for entry in node.get_publishers_info_by_topic('/map')}
            assert publishers == {'localization_map_server'}, publishers
            served = latest['/map']
            origin = served.info.origin.position
            assert (served.info.width, served.info.height) == (saved['width'], saved['height'])
            assert abs(served.info.resolution - saved['resolution']) < 1e-6
            assert math.dist((origin.x, origin.y), saved['origin'][:2]) < 1e-6
            assert list(served.data) == saved['data'], 'Map server output differs from saved map'
        for child in ('base_footprint', 'imu', 'lidar', 'turret_link'):
            assert tf.can_transform('map', child, Time()), child
        assert not conflicts, conflicts
        truth_readers = {e.node_name for e in node.get_subscriptions_info_by_topic('/arc/odin/pose_truth')}
        assert truth_readers == {'simulated_odin_localization_output'}, truth_readers
        odom_publishers = {e.node_name for e in node.get_publishers_info_by_topic('/robot/odometry')}
        assert odom_publishers == {'planar_robot_frame'}, odom_publishers
        from rclpy.qos import ReliabilityPolicy
        nav_publishers = node.get_publishers_info_by_topic('/arc/nav/odometry')
        assert len(nav_publishers) == 1 and nav_publishers[0].node_name == 'nav_odometry_qos'
        assert nav_publishers[0].qos_profile.reliability == ReliabilityPolicy.RELIABLE
        cmd_publishers = {e.node_name for e in node.get_publishers_info_by_topic('/cmd_vel')}
        assert cmd_publishers == {'collision_monitor'}, cmd_publishers
        if args.controls_sha:
            import hashlib
            script = FilePath('/deps/controls_odin1_nav/ros_ws/src/ultraviolet_odin1_nav/scripts/mcu_velocity_adapter.py')
            actual = hashlib.sha256(script.read_bytes()).hexdigest()
            assert actual == args.controls_sha, 'Mounted production adapter differs from selected source'
            processes = []
            for proc in FilePath('/proc').glob('[0-9]*/cmdline'):
                try:
                    if str(script).encode() in proc.read_bytes().split(bytes([0])):
                        processes.append(proc.parent.name)
                except OSError:
                    pass
            assert len(processes) == 1, ('Expected exactly one selected production adapter', processes)
            report['production_adapter'] = dict(sha256=actual, script=str(script), pid=processes[0])
            if not saved:
                binary = FilePath('/arc/workspace/install/ultraviolet_odin1_nav/lib/ultraviolet_odin1_nav/calibrated_octomap_server')
                running = []
                for exe in FilePath('/proc').glob('[0-9]*/exe'):
                    try:
                        if exe.resolve() == binary.resolve():
                            running.append(exe.parent.name)
                    except OSError:
                        pass
                assert len(running) == 1, ('Selected workspace mapping executable is not running', running)
                report['production_mapping_binary'] = dict(path=str(binary.resolve()), pid=running[0],
                    sha256=hashlib.sha256(binary.read_bytes()).hexdigest())
        if args.max_linear_speed is not None:
            from rcl_interfaces.srv import GetParameters
            client = node.create_client(GetParameters, '/mcu_velocity_adapter/get_parameters')
            assert client.wait_for_service(timeout_sec=10)
            request = GetParameters.Request()
            request.names = ['max_linear_speed']
            future = client.call_async(request)
            wait(future.done, 10, 'Production speed parameter did not answer')
            actual = future.result().values[0].double_value
            assert abs(actual - args.max_linear_speed) < 1e-6, actual
            report['production_max_linear_speed'] = actual
            node.destroy_client(client)
        grid = latest['/map']
        assert any(v == 0 for v in grid.data) and any(v > 50 for v in grid.data), 'No free/occupied sensor map'
        assert map_trajectory, 'No localized map-frame robot pose'
        positions = map_trajectory
        start = positions[-1]
        expected_start = (args.expected_start_x, args.expected_start_y)
        assert math.dist(start, expected_start) < 0.5, ('Unexpected acceptance spawn', start)
        snapshot()
        if args.behavior:
            assert latest['/robot_status'].current_hp == SENTRY_MAX_HP     # full health, real HP
            referee({'action': 'set', 'field': 'heat', 'value': 50},
                    '/robot_status', 'shooter_heat', 50)
            referee({'action': 'start'}, '/game_status', 'game_progress', 4)

            def behavior():
                try:
                    return json.loads(latest['/behavior/state'].data)
                except (KeyError, TypeError, ValueError):
                    return {}
            wait(lambda: behavior().get('mission') == 'APPROACH_OBJECTIVE', 10,
                 'Behavior did not enter patrol')
            wait(lambda: math.dist(start, positions[-1]) > 2.0, 180,
                 'Behavior patrol did not move through production Nav2/chassis')
            wait(lambda: behavior().get('mode') == 'spin', 90,
                 'Behavior did not invoke production Nav2 Spin')
            gimbal_samples = []
            end = time.monotonic() + 4
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
                if '/gimbal/attitude' in latest:
                    gimbal_samples.append(latest['/gimbal/attitude'].yaw)
            assert gimbal_samples and max(gimbal_samples) - min(gimbal_samples) > math.radians(10), \
                'Gimbal did not sweep through production serial bridge'
            # A quarter of full health, below the default rules' 252.
            referee({'action': 'set', 'field': 'hp', 'value': 100},
                    '/robot_status', 'current_hp', 100)
            wait(lambda: behavior().get('mission') == 'RECOVER_HOME', 10,
                 'Low HP did not select retreat')
            wait(lambda: math.dist(positions[-1], (-1.8, -1.5)) < .35, 180,
                 'Retreat did not reach red home')
            referee({'action': 'end'}, '/game_status', 'game_progress', 5)
            wait(lambda: behavior().get('mode') == 'stopped', 10,
                 'Ended match did not stop behavior')
            wait(lambda: abs(latest['/robot/odometry'].twist.twist.linear.x) < .02 and
                         abs(latest['/robot/odometry'].twist.twist.linear.y) < .02 and
                         abs(latest['/robot/odometry'].twist.twist.angular.z) < .03,
                 10, 'Robot did not stop after match ended')
            report.update(behavior=True, behavior_state=behavior(),
                          referee_transport='Controls ROS state; ammo is an ArcSim-only adapter',
                          gimbal_sweep_rad=max(gimbal_samples) - min(gimbal_samples))
        else:
            goal = (1.2, -0.7)  # direct route intersects inflated box_low; Nav2 must go around it
            post_goal(*goal)
            def completed():
                status = latest.get('/navigate_to_pose/_action/status')
                if not status or not status.status_list:
                    return False
                code = status.status_list[-1].status
                if code in (5, 6):
                    raise AssertionError('Production Nav2 canceled/aborted: ' + str(code))
                return code == 4 and math.dist(positions[-1], goal) < 0.35
            wait(completed, 240, 'Navigation did not reach the goal')
        moving = {'/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel', '/arc/vmcu/cmd_vel', '/mcu/cmd_vel_echo'}
        assert moving <= latest.keys(), moving - latest.keys()
        assert all(peak_commands.get(t, 0) > .01 for t in moving), peak_commands
        if args.max_linear_speed is not None:
            assert peak_commands['/cmd_vel'] > args.max_linear_speed + .02, peak_commands
            assert .01 < peak_commands['/arc/vmcu/cmd_vel'] <= args.max_linear_speed + .002, peak_commands
            assert .01 < peak_commands['/mcu/cmd_vel_echo'] <= args.max_linear_speed + .002, peak_commands
        assert math.dist(start, positions[-1]) > 2.0 or args.behavior
        # Distance from robot center to the real 0.6 x 0.6 box at (0,-1.5).
        clearance = min(math.hypot(max(abs(x)-0.3, 0), max(abs(y+1.5)-0.3, 0)) for x,y in positions)
        assert clearance > 0.39, ('Insufficient actual box clearance', clearance)
        assert paths and any(len(p) > 2 for p in paths), 'No production plan received'
        wait(lambda: abs(latest['/robot/odometry'].twist.twist.linear.x) < .02 and
                     abs(latest['/robot/odometry'].twist.twist.linear.y) < .02, 10, 'Robot did not stop')
        report.update(passed=True, start=start, finish=positions[-1], minimum_box_clearance=clearance,
                      samples=len(positions), odometry_samples=len(trajectory), stream_counts=counts, tf_parents=parents,
                      peak_commands=peak_commands)
    except Exception as error:
        report['error'] = str(error)
        raise
    finally:
        report.update(stream_counts=counts, tf_parents=parents, peak_commands=peak_commands,
                      samples=len(map_trajectory), odometry_samples=len(trajectory), plans_received=len(paths),
                      finish=map_trajectory[-1] if map_trajectory else None)
        try:
            snapshot(final=True)
        except Exception as error:
            report['snapshot_error'] = str(error)
        # Cancel any active navigation before the owning verification command shuts down.
        client = node.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        if client.wait_for_service(timeout_sec=2):
            future = client.call_async(CancelGoal.Request())
            try:
                wait(future.done, 3, 'cancel timeout')
            except AssertionError:
                pass
        print(json.dumps(report, indent=2), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
