#!/usr/bin/env python3
"""ArcSim dashboard bridge: one ROS node in the simulator container.

Subscribes to the simulation's topics, keeps only the latest values
(dashboard_state.State), and serves dashboard-shaped data on 127.0.0.1:

    GET /health       {"ok": true, ...}
    GET /state        dashboard_state.State.snapshot() as JSON
    GET /camera.jpg   the latest /camera/image as JPEG (404 while there is none)

POST /fire, /control, /goal, /route, /referee and /opponent expose the existing
practice inputs. Driving uses an exclusive, expiring lease; opponent changes
select the existing target driver's trajectory. No referee rules or aim
commands are generated here. ./arc up
starts it after the readiness gates (not for ./arc check --live or the
benchmark); the ArcSim dashboard server proxies it, so the browser needs no ROS.

    python3 dashboard_bridge.py [--port 8767] [--camera-fps 8]
"""
import argparse
import collections
import fcntl
import signal
import math
import http.server
import json
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dashboard_state import State, load_pinhole, plate_geometry, Pinhole, pose_in  # noqa: E402
import coverage  # noqa: E402
# The Sentry's HP scale. Installed in the image; from this checkout when run from it (host tests).
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sentry_sim'))
from sentry_sim.health import SENTRY_MAX_HP  # noqa: E402

PLATE_TOPICS = [f'/aim_target/plate_{i}/pose' for i in range(4)]
POST_LIMIT = 2048
# A whole rules document, as arc_sim.behavior_rules.MAX_XML_BYTES limits it.
RULES_POST_LIMIT = 64 * 1024


class Bridge(Node):
    def __init__(self, state, camera_fps, shooter=False, autonomy=False, referee=False,
                 match_autonomy=False):
        super().__init__('arc_dashboard_bridge',
                         parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.state, self.lock = state, threading.Lock()
        self.jpeg, self.jpeg_stamp = None, 0.0
        self.frames = collections.deque(maxlen=3)      # (JPEG, its sim stamp as rclpy Time, wall time encoded)
        self.markers_shown, self.markers_at = 0, 0.0
        self.camera_requested_until = 0.0
        self.clock_wall = 0.0
        self.last_shot_wall = 0.0
        self.control_file, self.control_pub, self.control_owner = None, None, None
        self.control_at, self.fire_at = 0.0, 0.0
        self.referee_messages = {}
        self.referee_pending = None
        self.referee_ammo = 0
        self.behavior = None
        self.grid = None
        self.route, self.route_lock, self.route_seq = coverage.RouteRunner(), threading.Lock(), None
        self.autonomy = autonomy
        self.match_autonomy = match_autonomy
        self.referee_enabled = referee
        self.state.autonomy['enabled'] = autonomy
        self.state.shooting['enabled'] = shooter
        from std_msgs.msg import Int32, String
        self.fire_pub = self.create_publisher(Int32, '/shooter/fire', 10) if shooter else None
        if referee:
            from rm_decision_interfaces.msg import GameStatus, RobotStatus
            from std_msgs.msg import UInt16
            from rclpy.qos import QoSProfile, DurabilityPolicy
            retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.referee_game_pub = self.create_publisher(
                GameStatus, '/referee_sim/set_game_status', 1)
            self.referee_robot_pub = self.create_publisher(
                RobotStatus, '/referee_sim/set_robot_status', 1)
            self.referee_ammo_pub = self.create_publisher(
                UInt16, '/arc/referee/ammo', retained)
            self.referee_ammo_pub.publish(UInt16(data=self.referee_ammo))
            for topic, message in (('/game_status', GameStatus), ('/robot_status', RobotStatus)):
                self.create_subscription(message, topic,
                    lambda msg, key=topic: self.on_referee(key, msg), 1)
            self.create_subscription(String, '/behavior/state', self.on_behavior, retained)
        if autonomy:
            from rclpy.qos import QoSProfile, DurabilityPolicy
            retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            from geometry_msgs.msg import PoseStamped
            from nav_msgs.msg import OccupancyGrid
            self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
            self.create_subscription(String, '/odin1/localization_source',
                lambda m: self.state.autonomy.update(localization=m.data), retained)
            self.create_subscription(OccupancyGrid, '/map', self.on_map, retained)
            if not match_autonomy:
                # Nav2's own word on the operator's goal: published only when a goal changes state.
                from action_msgs.msg import GoalStatusArray
                self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                         self.on_goal_status, retained)
                # Start localization / Patrol: the bridge sends the goals of a route one by one
                # (coverage.py). Planned on its own thread, so no ROS callback waits for it.
                self.state.autonomy['route'] = self.route.status()
                threading.Thread(target=self.route_loop, daemon=True).start()
        self.create_subscription(String, '/referee_system/shoot_info', self.on_shot, 100)
        self.create_subscription(String, '/referee_system/attack_info', self.on_impact, 100)
        from rcl_interfaces.srv import GetParameters, SetParameters, SetParametersAtomically
        self.opponent_params = self.create_client(SetParameters, '/aim_target_driver/set_parameters')
        self.chassis_params = self.create_client(SetParameters, '/swerve_controller/set_parameters')
        self.behavior_get = self.create_client(GetParameters, '/sentry_behavior/get_parameters')
        # Atomic: the loader must see rules_xml and rules_base_revision in one call.
        self.behavior_set = self.create_client(SetParametersAtomically,
                                               '/sentry_behavior/set_parameters_atomically')
        from rclpy.clock import Clock, ClockType
        self.create_timer(0.05, self.control_watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._last_sim_ns = None
        self.create_timer(0.05, self.on_sim_time, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.camera_period = 1.0 / max(camera_fps, 0.1)
        self._last_encode = 0.0
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Image
        from std_msgs.msg import Bool
        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        TransformListener(self.tf, self)
        # The arena frame. Without the nav stack that is odom. With it, it is map: the same as odom
        # while the robot maps, but on a saved map odom starts again at the spawn point.
        self.world = 'map' if autonomy else 'odom'
        self.odom_in_world = None
        if autonomy:
            self.create_timer(0.5, self.on_world_frame, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_subscription(Odometry, '/robot/odometry', self.on_odometry, qos_profile_sensor_data)
        for index, topic in enumerate(PLATE_TOPICS):
            self.create_subscription(Odometry, topic, lambda m, i=index: self.on_plate(m, i), 10)
        self.create_subscription(Bool, '/aim/plate_visible', self.on_visible, 10)
        self.create_subscription(Image, '/camera/image', self.on_image_raw, qos_profile_sensor_data, raw=True)
        # The POV overlay needs two cameras: the detector's (its own file) and the rendered one,
        # which says its intrinsics once and is then left alone.
        from sensor_msgs.msg import CameraInfo
        try:
            self.state.detector_camera, self.state.plate_model = load_pinhole(), plate_geometry()
        except (OSError, KeyError, ValueError) as error:
            self.get_logger().warning(f'no detection boxes: {error}')
        self.camera_info = self.create_subscription(CameraInfo, '/camera/camera_info', self.on_camera_info,
                                                    qos_profile_sensor_data)
        # Detected plates for RViz. Built and published only while something subscribes.
        from visualization_msgs.msg import MarkerArray
        self.marker_pub = self.create_publisher(MarkerArray, '/arc/detections/markers', 5)
        self.create_timer(0.2, self.clear_markers, clock=Clock(clock_type=ClockType.STEADY_TIME))
        try:
            from cv_auto_aim_interfaces.msg import AimSolution, Armors, GimbalAttitude, Target
        except ImportError:
            self.get_logger().warning('cv_auto_aim_interfaces is not built: no aim data')
        else:
            self.create_subscription(Armors, '/detector/armors', self.on_armors, 10)
            self.create_subscription(Target, '/processor/target',
                                     lambda m: self.on_target(m, 'processor'), 10)
            self.create_subscription(Target, '/tracker/target',
                                     lambda m: self.on_target(m, 'tracker'), 10)
            self.create_subscription(AimSolution, '/aim_solution', self.on_aim, 10)
            self.create_subscription(GimbalAttitude, '/gimbal/attitude', self.on_gimbal, 10)
        self.create_timer(0.05, self.on_tf)

    def on_referee(self, topic, msg):
        with self.lock:
            self.referee_messages[topic] = (msg, time.monotonic())
            pending = self.referee_pending
            if pending and topic == pending[0] and getattr(msg, pending[1]) == pending[2]:
                self.referee_pending = None

    def on_map(self, msg):
        info = msg.info
        grid = coverage.Grid(info.width, info.height, info.resolution,
                             info.origin.position.x, info.origin.position.y, msg.data)
        with self.lock:
            self.grid = grid
            self.state.autonomy.update(map_cells=len(msg.data) - msg.data.count(-1))

    def publish_goal(self, x, y, yaw):
        """Send one goal on the production Nav2 goal interface. Hold self.lock."""
        from geometry_msgs.msg import PoseStamped
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        self.goal_pub.publish(msg)
        return self.state.goal_sent(x, y, Time.from_msg(msg.header.stamp).nanoseconds / 1e9)

    def route_loop(self):
        failed = False
        while rclpy.ok():
            time.sleep(0.5)
            try:
                self.route_step()
                failed = False
            except Exception:
                if not failed:      # once, not twice a second
                    import traceback
                    self.get_logger().error('route step failed:\n' + traceback.format_exc())
                failed = True

    def route_step(self):
        with self.lock:
            now = time.monotonic()
            grid, pose, goal = self.grid, self.state.sentry_pose, self.state.autonomy['goal']
            status = goal['status'] if goal and goal['seq'] == self.route_seq else None
            running = now - self.clock_wall < 1.0
        with self.route_lock:
            if self.route.mode not in ('localizing', 'patrolling'):
                return
            # A paused simulation is not a robot that failed to arrive.
            target = self.route.step(now, grid, pose[:2] if pose else None, status) if running else None
            report = self.route.status()
        with self.lock:
            if target is not None and self.route.target == target:
                self.route_seq = self.publish_goal(target[0], target[1], 0.0)
            self.state.autonomy['route'] = report

    def route_action(self, body):
        action = body.get('action')
        if action not in ('localize', 'patrol', 'stop'):
            raise ValueError('Unknown route action')
        if self.match_autonomy:
            raise ValueError('The XML match tree owns navigation. Choose "Click to go" for localization and patrol.')
        with self.lock:
            if not self.autonomy or time.monotonic() - self.clock_wall > 0.3:
                raise ValueError('Autonomy is not running')
        with self.route_lock:
            moving = False
            if action == 'localize':
                self.route.start_localization()
            elif action == 'patrol':
                self.route.start_patrol()
            else:
                moving = self.route.stop()
            report = self.route.status()
        with self.lock:
            pose = self.state.sentry_pose
            if moving and pose is not None:
                # A goal where the robot already is ends the drive; Nav2 has no other stop here.
                self.route_seq = None
                self.publish_goal(pose[0], pose[1], 0.0)
            self.state.autonomy['route'] = report
        return {'ok': True, 'message': report['text'], 'route': report}

    def on_goal_status(self, msg):
        with self.lock:
            self.state.goal_statuses([(Time.from_msg(s.goal_info.stamp).nanoseconds / 1e9, s.status)
                                      for s in msg.status_list])

    def on_behavior(self, msg):
        try:
            value = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if isinstance(value, dict):
            with self.lock:
                self.behavior = value

    def referee_status(self):
        # Caller holds self.lock. Display received state, never optimistic commands.
        now = time.monotonic()
        available = self.referee_enabled and now - self.clock_wall < 0.5
        for topic in ('/game_status', '/robot_status'):
            sources = self.get_publishers_info_by_topic(topic) if self.referee_enabled else []
            sample = self.referee_messages.get(topic)
            available = available and (len(sources) == 1 and sources[0].node_name == 'fake_referee'
                and sources[0].node_namespace == '/' and sample is not None and now - sample[1] < 1.5)
        data = {'available': bool(available), 'transport': 'Controls ROS match state',
                'reason': '' if available else 'Waiting for one live production fake_referee source',
                'ammo': self.referee_ammo, 'behavior': self.behavior}
        for topic, key, fields in (
            ('/game_status', 'game', ('game_progress', 'stage_remain_time')),
            ('/robot_status', 'robot', ('robot_id', 'current_hp', 'shooter_heat', 'team_color', 'is_attacked'))):
            sample = self.referee_messages.get(topic)
            data[key] = {name: getattr(sample[0], name) for name in fields} if sample else None
        return data

    def referee_action(self, body):
        # Use the production test source's command topics; it alone owns state.
        import copy
        with self.lock:
            if not self.referee_status()['available']:
                raise ValueError('Referee input unavailable, stale, or has duplicate publishers')
            if self.referee_pending and time.monotonic() - self.referee_pending[3] < 1.5:
                raise ValueError('Waiting for the referee to publish the previous change')
            action = body.get('action')
            if action in ('start', 'reset', 'end'):
                msg = copy.deepcopy(self.referee_messages['/game_status'][0])
                # Confirmed production idle/running fixture values, not a rule engine.
                msg.game_progress = {'start': 4, 'reset': 0, 'end': 5}[action]
                self.referee_game_pub.publish(msg)
                self.referee_pending = ('/game_status', 'game_progress', msg.game_progress, time.monotonic())
            elif action == 'set' and body.get('field') == 'ammo':
                from std_msgs.msg import UInt16
                value = body.get('value')
                if isinstance(value, bool) or not str(value).isdigit() or not 0 <= int(value) <= 65535:
                    raise ValueError('Ammo must be a whole number from 0 to 65535')
                self.referee_ammo = int(value)
                self.referee_ammo_pub.publish(UInt16(data=self.referee_ammo))
            elif action == 'set' and body.get('field') in ('hp', 'heat'):
                value = body.get('value')
                maximum = SENTRY_MAX_HP if body['field'] == 'hp' else 65535
                if isinstance(value, bool) or not str(value).isdigit() or not 0 <= int(value) <= maximum:
                    raise ValueError(f'{body["field"].upper()} must be a whole number from 0 to {maximum}')
                msg = copy.deepcopy(self.referee_messages['/robot_status'][0])
                setattr(msg, 'current_hp' if body['field'] == 'hp' else 'shooter_heat', int(value))
                self.referee_robot_pub.publish(msg)
                field = 'current_hp' if body['field'] == 'hp' else 'shooter_heat'
                self.referee_pending = ('/robot_status', field, int(value), time.monotonic())
            else:
                raise ValueError('Supported test inputs: Running, idle, ended, HP, heat and simulated ammo')
        return {'ok': True, 'message': 'Test input submitted; displayed state comes from the referee publisher'}

    def chassis_action(self, body):
        """Change simulated drivetrain yaw without commanding the independent gimbal."""
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters
        mode = body.get('motion')
        rates = {'follow': 0.0, 'left': 1.0, 'right': -1.0}
        if mode not in rates:
            raise ValueError('Chassis motion must be follow, left or right')
        if not self.chassis_params.wait_for_service(timeout_sec=.25):
            raise ValueError('The simulated drivetrain is not running')
        request = SetParameters.Request(parameters=[Parameter(
            name='chassis_spin_rate', value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=rates[mode]))])
        future = self.chassis_params.call_async(request)
        completed = threading.Event()
        future.add_done_callback(lambda _future: completed.set())
        if not completed.wait(2.0):
            raise ValueError('The simulated drivetrain did not answer')
        response = future.result()
        if not response or not response.results or not response.results[0].successful:
            raise ValueError(response.results[0].reason if response and response.results else 'No response')
        return {'ok': True, 'motion': mode, 'message': f'Chassis: {mode}'}

    def opponent_action(self, body):
        """Select the existing target driver's motion; it remains the sole motion owner."""
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters
        motion = str(body.get('motion', '')).strip().lower()
        allowed = ('static', 'constant', 'strafe', 'circle', 'spin', 'keyboard')
        if motion not in allowed:
            raise ValueError('Opponent motion must be one of: ' + ', '.join(allowed))
        if not self.opponent_params.wait_for_service(timeout_sec=0.25):
            raise ValueError('The scripted opponent is not running')
        request = SetParameters.Request()
        request.parameters = [Parameter(name='trajectory', value=ParameterValue(
            type=ParameterType.PARAMETER_STRING, string_value=motion))]
        future = self.opponent_params.call_async(request)
        completed = threading.Event()
        future.add_done_callback(lambda _future: completed.set())
        if not completed.wait(2.0):
            raise ValueError('The scripted opponent did not answer')
        response = future.result()
        if response is None or not response.results or not response.results[0].successful:
            reason = response.results[0].reason if response and response.results else 'no response'
            raise ValueError('Opponent rejected the motion: ' + reason)
        return {'ok': True, 'motion': motion,
                'message': f'Opponent motion changed to {motion}'}

    def _behavior_call(self, client, request):
        if not client.wait_for_service(timeout_sec=0.25):
            raise ValueError('The behavior node is not running')
        future = client.call_async(request)
        completed = threading.Event()
        future.add_done_callback(lambda _future: completed.set())
        if not completed.wait(2.0):
            raise ValueError('The behavior node did not answer')
        response = future.result()
        if response is None:
            raise ValueError('The behavior node gave no answer')
        return response

    def rules_status(self):
        """The rules the behavior node is running. The revision is read before the text, so
        the text can only be newer than the revision: a race costs a needless "reload",
        never an Apply that silently replaces someone else's change."""
        from rcl_interfaces.srv import GetParameters
        with self.lock:
            behavior = self.behavior
        if not behavior or behavior.get('rules_revision') is None:
            raise ValueError('Rule boxes are available in a Match Autonomy run')
        request = GetParameters.Request()
        request.names = ['rules_xml']
        response = self._behavior_call(self.behavior_get, request)
        text = response.values[0].string_value if response.values else ''
        if not text:        # never replaced: the node is running its rules file
            with open(behavior['rules'], encoding='utf-8') as handle:
                text = handle.read()
        return {'xml': text, 'revision': behavior['rules_revision'], 'source': behavior.get('rules_source')}

    def rules_apply(self, body):
        """Hand rules to the behavior node, which alone decides whether they load. A refusal
        is a normal answer here: the caller tells a stale revision from invalid rules."""
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParametersAtomically
        text, base = body.get('xml'), body.get('base_revision')
        if not isinstance(text, str) or not text:
            raise ValueError('Expected the rules text')
        if isinstance(base, bool) or not isinstance(base, int) or base < 0:
            raise ValueError('Expected the revision these rules were based on')
        request = SetParametersAtomically.Request()
        request.parameters = [
            Parameter(name='rules_xml', value=ParameterValue(
                type=ParameterType.PARAMETER_STRING, string_value=text)),
            Parameter(name='rules_base_revision', value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=base))]
        result = self._behavior_call(self.behavior_set, request).result
        return {'ok': result.successful, 'reason': result.reason}

    def on_sim_time(self):
        """Steady 20 Hz: note when simulation time last advanced (operator inputs need a live
        clock) and show it. The node is on sim time already; a /clock subscription of its own
        took every Gazebo clock tick a second time."""
        sim_ns = self.get_clock().now().nanoseconds
        now = time.monotonic()
        with self.lock:
            if self.state.shooting['firing'] and now - self.last_shot_wall >= 0.8:
                self.state.shooting['firing'] = False
            if sim_ns != self._last_sim_ns:
                self._last_sim_ns = sim_ns
                self.clock_wall = now
                self.state.sim_time = sim_ns * 1e-9

    def on_shot(self, msg):
        if msg.data.startswith('sentry/small_shooter,'):
            with self.lock:
                self.state.shooting['shots'] += 1
                self.state.shooting['firing'] = True
                self.last_shot_wall = time.monotonic()

    def on_impact(self, msg):
        from sentry_sim.shooting import impact_event
        event = impact_event(msg.data)
        if event:
            with self.lock:
                event['sim_time'] = self.get_clock().now().nanoseconds * 1e-9
                self.state.shooting['impacts'].append(event)
                self.state.shooting['impacts'] = self.state.shooting['impacts'][-10:]

    def release_control(self):
        if self.control_pub:
            from geometry_msgs.msg import Twist
            self.control_pub.publish(Twist())
            self.destroy_publisher(self.control_pub)
            self.control_pub = None
        if self.control_file:
            self.control_file.close()
            self.control_file = None
        self.control_owner = None

    def control_watchdog(self):
        with self.lock:
            if self.control_file and time.monotonic() - self.control_at > 0.25:
                self.release_control()

    def operator_action(self, path, body):
        # The existing bridge is the only browser control endpoint. Its lease
        # shares a file lock with the terminal controller in this ROS domain.
        from std_msgs.msg import Int32
        from geometry_msgs.msg import Twist
        with self.lock:
            now = time.monotonic()
            if path == '/goal':
                if self.match_autonomy:
                    raise ValueError('The XML match tree owns navigation. Select Navigation mode for manual goals.')
                if not self.autonomy or now - self.clock_wall > 0.3:
                    raise ValueError('Autonomy is not running')
                x, y, yaw = (float(body.get(k, 0)) for k in ('x', 'y', 'yaw'))
                if not all(math.isfinite(v) for v in (x, y, yaw)) or abs(x) > 6 or abs(y) > 4:
                    raise ValueError('Goal must be finite and inside the competition arena')
                # The operator's own goal takes over from a localization sweep or a patrol.
                with self.route_lock:
                    if self.route.mode in ('localizing', 'patrolling'):
                        self.route.stop('Stopped: you sent your own goal.')
                    self.state.autonomy['route'] = self.route.status()
                seq = self.publish_goal(x, y, yaw)
                return {'ok': True, 'message': 'Goal submitted to production Nav2 goal interface', 'seq': seq}
            if path == '/fire':
                if not self.fire_pub:
                    raise ValueError('Shooting is disabled in this scenario')
                if now - self.clock_wall > 0.3:
                    raise ValueError('Simulation clock is stopped or stale')
                if now - self.fire_at < 0.15:
                    raise ValueError('Wait before firing another shot')
                self.fire_pub.publish(Int32(data=1))
                self.fire_at = now
                return {'ok': True, 'message': 'One manual practice shot requested'}
            if self.autonomy:
                raise ValueError('Nav2 owns driving in autonomy mode. Use the tactical-map goal control.')
            owner = body.get('owner')
            if not isinstance(owner, str) or not 1 <= len(owner) <= 80:
                raise ValueError('Invalid controller identity')
            if body.get('release'):
                if self.control_owner == owner:
                    self.release_control()
                return {'ok': True}
            values = [body.get(k, 0.0) for k in ('x', 'y', 'w')]
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                   or abs(v) > 1 for v in values):
                raise ValueError('Drive axes must be finite and normalized to [-1, 1]')
            if self.control_owner and self.control_owner != owner:
                raise ValueError('Another browser controller owns driving')
            if not self.control_file:
                handle = open(f'/tmp/arc_operator_{os.environ.get("ROS_DOMAIN_ID", "0")}.lock', 'a+')
                try:
                    fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    if body.get('kind') not in ('gamepad', 'browser_keyboard'):
                        handle.close()
                        raise ValueError('A terminal controller owns driving; close it first')
                    try:
                        handle.seek(0)
                        pid = int(handle.read())
                        with open(f'/proc/{pid}/cmdline', 'rb') as process:
                            args = process.read().split(bytes([0]))
                        if not any(a.endswith((b'/autoaim_control.py', b'/drive_teleop.py')) for a in args):
                            raise ValueError('The control lock does not identify an ArcSim controller')
                        os.kill(pid, signal.SIGTERM)
                        for _ in range(30):
                            try:
                                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                                break
                            except BlockingIOError:
                                time.sleep(0.02)
                        else:
                            raise ValueError('Terminal controller did not release control')
                    except (OSError, ValueError):
                        handle.close()
                        raise
                self.control_file = handle
                self.control_pub = self.create_publisher(Twist, '/cmd_vel', 10)
                self.control_owner = owner
            self.control_at = now
            message = Twist()
            if body.get('deadman') is True and now - self.clock_wall < 0.3:
                message.linear.x, message.linear.y = values[0] * 0.2, values[1] * 0.2
                message.angular.z = values[2] * 0.35
            self.control_pub.publish(message)
            return {'ok': True, 'message': 'Browser control active; release controls to stop'}

    def on_world_frame(self):
        """Where odom sits in the map. It does not move once the simulated Odin has localized."""
        from tf2_ros import TransformException
        try:
            t = self.tf.lookup_transform('map', 'odom', Time())
        except TransformException:
            return
        tr, q = t.transform.translation, t.transform.rotation
        self.odom_in_world = (tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w)

    def on_odometry(self, msg):
        p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        pose = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if self.world != 'odom':
            if self.odom_in_world is None:
                return          # not localized yet: no position is better than one in the wrong frame
            pose = pose_in(self.odom_in_world, pose)
        with self.lock:
            self.state.sentry_pose = pose
            self.state.sentry_twist = (t.linear.x, t.linear.y, t.angular.z)

    def on_plate(self, msg, index):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = msg.header.stamp          # read directly: this runs for every plate at the physics rate
        with self.lock:
            self.state.add_plate(index, stamp.sec + stamp.nanosec * 1e-9, (p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def on_visible(self, msg):
        with self.lock:
            self.state.plate_visible = bool(msg.data)

    def on_armors(self, msg):
        # Kept as published: the same message the tracker consumes, by its own stamp.
        armors = []
        for a in msg.armors:
            p, q = a.pose_camera.position, a.pose_camera.orientation
            armors.append({'bbox': [int(v) for v in a.bbox_xyxy],
                           'corners': [(c.x, c.y) for c in a.corners] if a.has_corners else [],
                           'confidence': float(a.confidence), 'number': int(a.armor_number),
                           'position': (p.x, p.y, p.z) if a.has_pose else None,
                           'orientation': (q.x, q.y, q.z, q.w)})
        with self.lock:
            self.state.add_detection(Time.from_msg(msg.header.stamp).nanoseconds / 1e9, armors)
            wanted = self.marker_pub.get_subscription_count() > 0
            drawn = self.state.detection_markers() if wanted else None
        if drawn:
            self.publish_markers(drawn, msg.header.stamp)

    def on_camera_info(self, msg):
        if self.camera_info is None or not msg.k[0]:
            return
        with self.lock:
            self.state.pov_camera = Pinhole(int(msg.width), int(msg.height), float(msg.k[0]), float(msg.k[4]),
                                            float(msg.k[2]), float(msg.k[5]))
        subscription, self.camera_info = self.camera_info, None
        self.destroy_subscription(subscription)

    def publish_markers(self, drawn, stamp):
        """One outline and one label per detected plate; plates no longer detected are deleted."""
        from geometry_msgs.msg import Point
        from visualization_msgs.msg import Marker, MarkerArray
        out = MarkerArray()
        for index, plate in enumerate(drawn['plates']):
            for kind, namespace in ((Marker.LINE_STRIP, 'detected_plate'), (Marker.TEXT_VIEW_FACING, 'detected_label')):
                m = Marker()
                m.header.frame_id, m.header.stamp = drawn['frame'], stamp
                m.ns, m.id, m.type, m.action = namespace, index, kind, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = plate['position']
                (m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z,
                 m.pose.orientation.w) = plate['orientation']
                # The aimed plate is yellow, thicker and says AIMED; the others are green.
                m.color.r, m.color.g, m.color.b, m.color.a = (1.0, 0.85, 0.2, 1.0) if plate['aimed'] else (0.3, 0.9, 0.45, 1.0)
                if kind == Marker.LINE_STRIP:
                    m.scale.x = 0.012 if plate['aimed'] else 0.006
                    m.points = [Point(x=x, y=y, z=z) for x, y, z in plate['outline']]
                else:
                    m.pose.position.z += 0.12
                    m.scale.z, m.text = 0.06, plate['label']
                out.markers.append(m)
        for index in range(len(drawn['plates']), self.markers_shown):
            for namespace in ('detected_plate', 'detected_label'):
                m = Marker()
                m.header.frame_id, m.header.stamp = drawn['frame'], stamp
                m.ns, m.id, m.action = namespace, index, Marker.DELETE
                out.markers.append(m)
        self.markers_shown, self.markers_at = len(drawn['plates']), time.monotonic()
        self.marker_pub.publish(out)

    def clear_markers(self):
        """The detector publishes nothing while no plate is detected, so its last outlines are
        deleted here once it has been silent for a moment."""
        if self.markers_shown and time.monotonic() - self.markers_at > 0.3:
            from visualization_msgs.msg import Marker, MarkerArray
            self.markers_shown = 0
            self.marker_pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))

    def on_target(self, msg, which):
        p, c = msg.pose.position, msg.robot_center
        with self.lock:
            self.state.set_target(
                which, msg.header.frame_id, bool(msg.has_target), int(msg.state),
                [p.x, p.y, p.z] if msg.has_pose else None,
                [c.x, c.y, c.z] if msg.has_robot_state else None,
                bool(msg.tracking), bool(msg.suggest_fire))
            if which == 'tracker':
                self.state.set_tracker_pick(bool(msg.has_target), msg.measurement_stamp_ns / 1e9,
                                            msg.bbox_xyxy, int(msg.track_id), bool(msg.is_coasting))

    def on_aim(self, msg):
        with self.lock:
            self.state.aim = {'has_solution': bool(msg.has_solution), 'yaw': float(msg.yaw),
                              'pitch': float(msg.pitch), 'suggest_fire': bool(msg.suggest_fire),
                              'status': msg.status, 'range': float(msg.range)}

    def on_gimbal(self, msg):
        with self.lock:
            self.state.gimbal = (float(msg.yaw), float(msg.pitch))

    def frame_to_serve(self):
        """(JPEG, stamp) for the POV: the newest frame whose own data has arrived.

        An image reaches the bridge before the detection and the TF of the same instant do. A
        frame is held back, for at most a quarter of a second, until TF covers it and the
        detector has published up to it; the frame before it is served meanwhile. When the
        detector is silent (no plate in view) only TF is waited for. Caller holds self.lock."""
        now, newest = time.monotonic(), (self.state.detections[-1][0] if self.state.detections else None)
        for jpeg, stamp, encoded in reversed(self.frames):
            at = stamp.nanoseconds / 1e9
            detecting = newest is not None and at - newest < 0.1
            if now - encoded > 0.25 or (self.tf.can_transform(self.world, 'pitch_link', stamp)
                                        and (not detecting or newest >= at)):
                return jpeg, stamp
        return self.frames[-1][:2]

    def frame_camera(self, stamp):
        """(stamp s, camera pose at that stamp) of a frame; no pose when TF does not cover the
        frame's time, so a true outline is never drawn from another moment's camera."""
        from dashboard_state import CAMERA_OFFSET_M, mat_vec, quat_to_matrix
        from tf2_ros import TransformException
        try:
            t = self.tf.lookup_transform(self.world, 'pitch_link', stamp)
        except TransformException:
            return stamp.nanoseconds / 1e9, None
        tr, q = t.transform.translation, t.transform.rotation
        r = quat_to_matrix(q.x, q.y, q.z, q.w)
        offset = mat_vec(r, CAMERA_OFFSET_M)
        return stamp.nanoseconds / 1e9, ([tr.x + offset[0], tr.y + offset[1], tr.z + offset[2]], r)

    def on_tf(self):
        from tf2_ros import TransformException
        try:
            t = self.tf.lookup_transform(self.world, 'pitch_link', Time())
        except TransformException:
            return
        tr, q = t.transform.translation, t.transform.rotation
        with self.lock:
            self.state.link = (tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w)

    def on_image_raw(self, data):
        # Keep the sensor untouched; deserialize only frames the POV will encode.
        now = time.monotonic()
        with self.lock:
            self.state.camera_frames += 1
        # Sensor production is unchanged. JPEG conversion is dashboard-only
        # work, so keep it dormant until a POV client asks for frames.
        if now > self.camera_requested_until:
            return
        if now - self._last_encode < self.camera_period:
            return
        self._last_encode = now
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import Image
        self.on_image(deserialize_message(data, Image))

    def on_image(self, msg):
        try:
            import cv2
            import numpy as np
            channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(msg.encoding)
            if channels is None:
                return
            image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            image = image[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
            if msg.encoding == 'rgb8':
                image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            elif msg.encoding == 'rgba8':
                image = cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
            elif msg.encoding == 'bgra8':
                image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
            ok, data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 70])
        except Exception as error:      # one bad frame must not stop the bridge
            self.get_logger().warning(f'camera frame not encoded: {error}', throttle_duration_sec=10)
            return
        if ok:
            # The frame keeps its own stamp, so boxes are matched to this frame and not to
            # whenever it is fetched.
            with self.lock:
                self.jpeg, self.jpeg_stamp = data.tobytes(), time.time()
                self.frames.append((self.jpeg, Time.from_msg(msg.header.stamp), time.monotonic()))


class EvaluationLog:
    """runs/<id>/eval.csv: one row per 0.1 s of simulation time while the target
    or gimbal is evaluable. Read by arc_sim/runsummary.py."""
    FIELDS = ('sim_time', 'target_center_error_m', 'target_plate_error_m',
              'gimbal_yaw_error_deg', 'gimbal_pitch_error_deg', 'has_solution', 'plate_visible')

    def __init__(self, bridge, path):
        import csv
        self.bridge, self.last = bridge, None
        self.handle = open(path, 'a', newline='', encoding='utf-8')
        self.writer = csv.writer(self.handle)
        if self.handle.tell() == 0:
            self.writer.writerow(self.FIELDS)
        bridge.create_timer(0.1, self.tick)

    def tick(self):
        with self.bridge.lock:
            state = self.bridge.state
            if state.sim_time is None or state.sim_time == self.last:
                return
            self.last = state.sim_time
            row = state.evaluation(state.opponent())
            aim = state.aim or {}
            visible = state.plate_visible
        if all(row[k] is None for k in row):
            return
        self.writer.writerow([round(self.last, 3)] + ['' if row[k] is None else row[k] for k in self.FIELDS[1:5]]
                             + [int(bool(aim.get('has_solution'))), '' if visible is None else int(visible)])
        self.handle.flush()


def serve(bridge, port):
    allowed = {f'127.0.0.1:{port}', f'localhost:{port}'}

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, body, content_type, pov=None):
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            if pov:
                self.send_header('X-Arc-Pov', pov)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            if (self.headers.get('Host', '') not in allowed or self.headers.get('Origin')
                    or self.headers.get('Content-Type') != 'application/json'):
                return self._send(403, b'{"error":"invalid control request"}', 'application/json')
            if self.path not in ('/fire', '/control', '/goal', '/route', '/referee', '/opponent', '/chassis', '/rules'):
                return self._send(404, b'{"error":"not found"}', 'application/json')
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 <= size <= (RULES_POST_LIMIT if self.path == '/rules' else POST_LIMIT):
                    raise ValueError('Request too large')
                body = json.loads(self.rfile.read(size))
                if not isinstance(body, dict):
                    raise ValueError('Expected a JSON object')
                result = (bridge.referee_action(body) if self.path == '/referee'
                          else bridge.opponent_action(body) if self.path == '/opponent'
                          else bridge.chassis_action(body) if self.path == '/chassis'
                          else bridge.rules_apply(body) if self.path == '/rules'
                          else bridge.route_action(body) if self.path == '/route'
                          else bridge.operator_action(self.path, body))
                return self._send(200, json.dumps(result).encode(), 'application/json')
            except (ValueError, OSError) as error:
                bridge.get_logger().warning(f'Operator request {self.path} rejected: {error}')
                return self._send(409, json.dumps({'error': str(error)}).encode(), 'application/json')
            except Exception:
                # Preserve the traceback in the run log and give the operator
                # an HTTP error instead of silently closing the connection.
                import traceback
                traceback.print_exc()
                return self._send(500, b'{"error":"Dashboard bridge error; see dashboard_bridge.log"}',
                                  'application/json')

        def do_GET(self):
            if self.headers.get('Host', '') not in allowed:
                return self._send(403, b'{"error": "bad host"}', 'application/json')
            if self.path == '/health':
                return self._send(200, json.dumps({'ok': True, 'pid': os.getpid()}).encode(),
                                  'application/json')
            if self.path == '/referee':
                with bridge.lock:
                    data = bridge.referee_status()
                return self._send(200, json.dumps(data).encode(), 'application/json')
            if self.path == '/rules':
                try:
                    data = bridge.rules_status()
                except (ValueError, OSError) as error:
                    return self._send(409, json.dumps({'error': str(error)}).encode(), 'application/json')
                return self._send(200, json.dumps(data).encode(), 'application/json')
            if self.path == '/state':
                with bridge.lock:
                    data = bridge.state.snapshot()
                    data['camera_jpeg_age_s'] = (round(time.time() - bridge.jpeg_stamp, 2)
                                                 if bridge.jpeg else None)
                return self._send(200, json.dumps(data).encode(), 'application/json')
            if self.path == '/camera.jpg':
                with bridge.lock:
                    bridge.camera_requested_until = time.monotonic() + 1.0
                    jpeg, pov = bridge.jpeg, None
                    if bridge.frames:
                        # The boxes travel with the frame they belong to (a few hundred bytes).
                        jpeg, stamp = bridge.frame_to_serve()
                        pov = json.dumps(bridge.state.pov_overlay(*bridge.frame_camera(stamp)), separators=(',', ':'))
                if jpeg is None:
                    return self._send(404, b'{"error": "no camera frame"}', 'application/json')
                return self._send(200, jpeg, 'image/jpeg', pov)
            self._send(404, b'{"error": "not found"}', 'application/json')

    server = http.server.ThreadingHTTPServer(('127.0.0.1', port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--shooter', action='store_true')
    parser.add_argument('--autonomy', action='store_true')
    parser.add_argument('--referee', action='store_true')
    parser.add_argument('--match-autonomy', action='store_true')
    parser.add_argument('--port', type=int, default=8767)
    parser.add_argument('--camera-fps', type=float, default=8.0)
    parser.add_argument('--eval-csv', default='',
                        help='write the truth-vs-estimate evaluation here at 10 Hz (simulation time)')
    args, _ = parser.parse_known_args()
    rclpy.init()
    bridge = Bridge(State(), args.camera_fps, args.shooter, args.autonomy, args.referee,
                    args.match_autonomy)
    if args.eval_csv and not args.autonomy:
        EvaluationLog(bridge, args.eval_csv)
    server = serve(bridge, args.port)
    bridge.get_logger().info(f'dashboard bridge on 127.0.0.1:{args.port}')
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.release_control()
        server.shutdown()
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
