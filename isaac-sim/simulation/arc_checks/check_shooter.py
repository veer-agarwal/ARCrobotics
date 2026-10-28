#!/usr/bin/env python3
"""Fire the Sentry's real Gazebo shooter at the real opponent armor and an intervening obstacle.

Runs after the gimbal/camera/chassis checks. Holds the opponent still, leaves
production aiming in charge, and uses measured barrel TF to place an obstruction.
A contact event must come from physics, independently of /aim/hit ray scoring.
Always cancels queued fire, removes its target, and restores the opponent.
"""
import fcntl
import json
import math
import os
import re
import subprocess
import tempfile
import time
import urllib.request
import urllib.error

from sentry_sim.shooting import impact_event

import rclpy
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import GetParameters, SetParameters
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Int32, String, Bool
from tf2_ros import Buffer, TransformListener


def gz_service(name, reqtype, reptype, request):
    result = subprocess.run(['gz', 'service', '-s', '/world/arc_arena/' + name,
        '--reqtype', reqtype, '--reptype', reptype, '--timeout', '5000', '--req', request],
        capture_output=True, text=True, timeout=8)
    if result.returncode or (reptype == 'gz.msgs.Boolean' and
                             not re.search(r'data:\s*true', result.stdout)):
        raise RuntimeError(f'{name}: {result.stdout} {result.stderr}')
    return result.stdout


def main():
    rclpy.init()
    node = Node('arc_check_shooter', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    fire = node.create_publisher(Int32, '/shooter/fire', 10)
    shots, contacts, ray_hits, velocities, odometry = [], [], [], [], []
    node.create_subscription(Twist, "/cmd_vel", velocities.append, 50)
    node.create_subscription(Odometry, "/robot/odometry", odometry.append, 50)
    node.create_subscription(String, '/referee_system/shoot_info', lambda m: shots.append(m.data), 100)
    node.create_subscription(String, '/referee_system/attack_info', lambda m: contacts.append(m.data), 100)
    node.create_subscription(Bool, '/aim/hit', lambda m: ray_hits.append(m.data), 100)
    getter = node.create_client(GetParameters, '/aim_target_driver/get_parameters')
    setter = node.create_client(SetParameters, '/aim_target_driver/set_parameters')
    target = 'arc_shooter_check_' + str(os.getpid())
    paused, created, filename = None, False, None
    result = {'pass': False}

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    def call(client, request):
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError(f'{client.srv_name}: service missing')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'{client.srv_name}: no response')
        return future.result()

    def pause(value):
        request = SetParameters.Request(parameters=[Parameter(name='paused',
            value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value))])
        reply = call(setter, request)
        if not reply.results[0].successful:
            raise RuntimeError(reply.results[0].reason)

    try:
        reply = call(getter, GetParameters.Request(names=['paused']))
        if reply.values[0].type != ParameterType.PARAMETER_BOOL:
            raise RuntimeError('opponent paused parameter is not a bool')
        paused = reply.values[0].bool_value
        pause(True)
        # A new node needs seconds to discover the bridge and the odometry
        # publisher (DDS participant discovery, each on its own schedule);
        # until then the bridge's lazily created /cmd_vel publisher, the
        # commands on it and the chassis motion are invisible here.
        deadline = time.monotonic() + 10
        while 'arc_dashboard_bridge' not in node.get_node_names() or not odometry:
            if time.monotonic() > deadline:
                raise RuntimeError('arc_dashboard_bridge or /robot/odometry not discovered within 10 s')
            spin(0.05)
        def control(body):
            request = urllib.request.Request('http://127.0.0.1:8767/control',
                data=json.dumps(body).encode(), headers={'Content-Type': 'application/json'})
            with urllib.request.urlopen(request, timeout=3) as response:
                return json.load(response)

        owner = 'arc-verification'
        # Exercise the real browser endpoint without requiring controller hardware.
        control({'owner': owner, 'deadman': False, 'x': 1.0})
        spin(0.1)
        if velocities and any(abs(v.linear.x) > 1e-6 for v in velocities[-1:]):
            raise RuntimeError('Deadman release did not command zero')
        try:
            control({'owner': 'competing-controller', 'deadman': True, 'x': 1.0})
        except urllib.error.HTTPError as error:
            if error.code != 409:
                raise
        else:
            raise RuntimeError('A second controller acquired an active lease')
        with open(f'/tmp/arc_operator_{os.environ.get("ROS_DOMAIN_ID", "0")}.lock', 'a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                pass
            else:
                raise RuntimeError('Browser lease did not exclude the terminal controller')
        for _ in range(8):
            control({'owner': owner, 'deadman': True, 'x': 0.5})
            spin(0.05)
        publishers = node.get_publishers_info_by_topic('/cmd_vel')
        if [p.node_name for p in publishers] != ['arc_dashboard_bridge']:
            raise RuntimeError(f'Unexpected command owners: {[p.node_name for p in publishers]}')
        if not any(abs(v.linear.x - 0.1) < 1e-6 for v in velocities):
            raise RuntimeError('Gamepad endpoint did not use the production /cmd_vel path')
        spin(1.0)  # stop heartbeat: monotonic watchdog must zero and release
        if not velocities or abs(velocities[-1].linear.x) > 1e-6:
            raise RuntimeError('Browser disconnect did not publish zero')
        if not odometry or math.hypot(odometry[-1].twist.twist.linear.x,
                                     odometry[-1].twist.twist.linear.y) > 0.02:
            raise RuntimeError('Chassis did not stop after browser disconnect')
        control({'owner': owner, 'release': True})
        result['operator_control'] = 'PASS deadman, exclusive owner, production cmd_vel, disconnect stop'
        spin(4)
        if fire.get_subscription_count() < 1:
            raise RuntimeError('no ROS-Gazebo fire bridge')
        def manual_fire():
            request = urllib.request.Request('http://127.0.0.1:8767/fire', data=b'{}',
                                             headers={'Content-Type': 'application/json'})
            with urllib.request.urlopen(request, timeout=3) as response:
                if not json.load(response).get('ok'):
                    raise RuntimeError('Dashboard Fire endpoint refused the shot')

        # The production solver remains the sole source of gimbal commands.
        # No temporary target, aim override or synthetic hit is used here.
        shots.clear()
        contacts.clear()
        for _ in range(3):
            manual_fire()
            spin(0.3)
        spin(3)
        own_shots = [s for s in shots if s.startswith('sentry/small_shooter,')]
        own_contacts = [impact_event(c) for c in contacts if c.startswith('sentry/small_shooter,')]
        if len(own_shots) != 3 or len(own_contacts) != 3 or not all(
                e and e['kind'] == 'armor' and e['robot'] == 'opponent'
                and e['plate'] in range(4) for e in own_contacts):
            raise RuntimeError(f'expected 3 real opponent armor contacts: shots={own_shots}, contacts={own_contacts}')
        result['armor_contacts'] = own_contacts
        tf = buffer.lookup_transform('odom', 'pitch_link', Time()).transform
        q = tf.rotation
        forward = (1 - 2*(q.y*q.y + q.z*q.z),
                   2*(q.x*q.y + q.w*q.z), 2*(q.x*q.z - q.w*q.y))
        centre = [v + 0.82*d for v, d in zip(
            (tf.translation.x, tf.translation.y, tf.translation.z), forward)]
        sdf = (f'<sdf version="1.9"><model name="{target}"><static>true</static>'
               f'<pose>{centre[0]} {centre[1]} {centre[2]} 0 0 0</pose><link name="wall">'
               '<collision name="obstruction"><geometry><box><size>0.4 0.4 0.4</size>'
               '</box></geometry></collision><visual name="wall"><geometry><box>'
               '<size>0.4 0.4 0.4</size></box></geometry></visual></link></model></sdf>')
        with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False) as model:
            model.write(sdf)
            filename = model.name
        gz_service('create', 'gz.msgs.EntityFactory', 'gz.msgs.Boolean',
                   f'sdf_filename: "{filename}" allow_renaming: false')
        created = True
        spin(0.5)
        manual_fire()
        spin(2)
        own_contacts = [impact_event(c) for c in contacts if c.startswith('sentry/small_shooter,')]
        if len(own_contacts) != 4 or own_contacts[-1]['kind'] != 'wall' or target not in own_contacts[-1]['target']:
            raise RuntimeError(f'Intervening wall did not stop the shot: {own_contacts}')
        result['obstacle_contact'] = own_contacts[-1]
        # Invalid counts must not fire, and zero must leave the queue empty.
        for count in (0, -1, 101):
            fire.publish(Int32(data=count))
            spin(0.2)
        spin(0.5)
        if len([s for s in shots if s.startswith('sentry/small_shooter,')]) != 4:
            raise RuntimeError('invalid/zero burst produced additional shots')
        scene = gz_service('scene/info', 'gz.msgs.Empty', 'gz.msgs.Scene', '')
        if re.search(r'name:\s*"sentry_small_shooter_\d+"', scene):
            raise RuntimeError('projectile entity leaked after contact')
        result.update({'pass': True, 'shots': list(shots), 'contacts': own_contacts,
                       'obstacle_centre_m': centre, 'projectiles_removed': True,
                       'aim_ray_samples': len(ray_hits)})
        print('PASS shooter: 3 real armor hits, 1 blocked shot, entities removed; '
              'invalid/zero commands silent. /aim/hit is a separate ray score.', flush=True)
    except Exception as error:
        result['error'] = str(error)
        print(f'FAIL shooter: {error}', flush=True)
    finally:
        try:
            control({'owner': 'arc-verification', 'release': True})
        except Exception:
            pass  # watchdog still releases a lost HTTP client
        try:
            fire.publish(Int32(data=0))
            spin(0.2)
            if created:
                gz_service('remove', 'gz.msgs.Entity', 'gz.msgs.Boolean',
                           f'name: "{target}" type: MODEL')
            if paused is not None:
                pause(paused)
        except Exception as error:
            result.update({'pass': False, 'cleanup_error': str(error)})
            print(f'FAIL shooter cleanup: {error}', flush=True)
        if filename:
            os.unlink(filename)
        node.destroy_node()
        rclpy.try_shutdown()
    print('ARC_SHOOTER_RESULT=' + json.dumps(result), flush=True)
    return 0 if result['pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
