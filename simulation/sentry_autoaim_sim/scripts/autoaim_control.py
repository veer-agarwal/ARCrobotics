#!/usr/bin/env python3
"""One interactive controller for a running auto-aim simulation: drive the Sentry and the target (robot 2,
or the single plate) at the same time, spin the target, and switch it between manual driving and its
automatic trajectories, from a single terminal.

    ./arc up scenarios/sentry_vs_opponent.yaml --drive   # ArcSim: start the sim, controller in this terminal
    ./arc control                                        # ArcSim: attach to a run that is already up
    ros2 run sentry_autoaim_sim autoaim_control.py       # directly, with ROS_DOMAIN_ID set

It connects to a simulation that is already running; it never starts or stops nodes. What it does:

  Sentry        geometry_msgs/Twist on /cmd_vel, the same topic and the same ramping as
                sentry_sim's drive_teleop.py (its DriveLogic is reused, not copied).
  Target manual geometry_msgs/Twist on /aim_target/cmd_vel_world (world frame, as seen from the Sentry's
                side; mirrored for team blue), read by aim_target_driver.py while its trajectory is
                'keyboard'. A target key during a trajectory calls its take_over service first.
  Target auto   the `trajectory` and `paused` parameters of aim_target_driver.py, set through its
                parameter service. That node stays the only publisher of the target's joint commands,
                so automatic motion and manual driving never fight; see sentry_autoaim_sim/control.py.

Keys (sentry_autoaim_sim/control.py): W/A/S/D + Q/E the Sentry, I/J/K/L + U/O the target, at the same
time; arrow keys spin the target (Left/Right start CCW/CW, Up faster, Down stop); Shift boost, SPACE stop
both, +/- speed, P pause/resume the target, M manual, 1-5 trajectory, R reset the target to its spawn
pose, C chase/free camera, H help, ESC quit (both robots are stopped).

gimbal_mode and the auto-aim stack stay launch-time arguments: gimbal_mode decides the yaw joint of the
spawned robot model, and changing it at run time would desync the Type C emulator, the ground-truth
detector and the scorer. The controller shows the mode and does not pretend to switch it.
"""
import argparse
import fcntl
import signal
import importlib.util
import os
import select
import subprocess
import sys
import time

# colcon --symlink-install symlinks each file that existed at build time, so a module added since the
# last build is missing from the installed package even though this script can see it. Run from the
# source tree in that case instead of failing on the import.
if importlib.util.find_spec('sentry_autoaim_sim') is None or \
        importlib.util.find_spec('sentry_autoaim_sim.control') is None:
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))

CONTROL_RATE_HZ = 30.0
DRIVER_NODE = 'aim_target_driver'
EMULATOR_NODE = 'typec_gimbal_emulator'
SENTRY_TOPIC = '/cmd_vel'
TARGET_TOPIC = '/aim_target/cmd_vel_world'
RESET_SERVICE = 'reset_target'
TAKE_OVER_SERVICE = 'take_over'
METRICS_NODE = 'aim_metrics'


def load_drive_logic():
    """DriveLogic from sentry_sim's scripts/drive_teleop.py.

    It is installed as an executable, not as an importable module, so it is loaded from its file the way
    sim.launch.py finds build_model.py: the installed lib directory first, then the source tree.
    """
    candidates = []
    try:
        from ament_index_python.packages import get_package_prefix
        candidates.append(os.path.join(get_package_prefix('sentry_sim'), 'lib', 'sentry_sim',
                                       'drive_teleop.py'))
    except Exception:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    candidates.append(os.path.join(here, '..', '..', 'sentry_sim', 'scripts', 'drive_teleop.py'))
    for candidate in candidates:
        if os.path.isfile(candidate):
            spec = importlib.util.spec_from_file_location('drive_teleop', candidate)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return module.DriveLogic
    raise RuntimeError('drive_teleop.py not found; tried ' + ', '.join(candidates))


def toggle_camera():
    """chase_cam.py --toggle, next to drive_teleop.py in sentry_sim."""
    try:
        from ament_index_python.packages import get_package_prefix
        script = os.path.join(get_package_prefix('sentry_sim'), 'lib', 'sentry_sim', 'chase_cam.py')
    except Exception:
        return
    if os.path.isfile(script):
        try:
            subprocess.Popen([sys.executable, script, '--toggle'], stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL, start_new_session=True)
        except OSError:
            pass


class DriverParameters:
    """aim_target_driver.py's `trajectory` and `paused` parameters, and its reset service."""

    def __init__(self, node, name=DRIVER_NODE, timeout_s=5.0):
        from rcl_interfaces.srv import GetParameters, SetParameters
        from std_srvs.srv import Trigger
        self.node = node
        self.timeout_s = timeout_s
        self.get = node.create_client(GetParameters, f'/{name}/get_parameters')
        self.set = node.create_client(SetParameters, f'/{name}/set_parameters')
        self.reset = node.create_client(Trigger, f'/{name}/{RESET_SERVICE}')
        self.take = node.create_client(Trigger, f'/{name}/{TAKE_OVER_SERVICE}')
        self.name = name
        self._get_request = GetParameters.Request
        self._set_request = SetParameters.Request
        self._trigger_request = Trigger.Request

    def wait(self):
        return self.get.wait_for_service(timeout_sec=self.timeout_s)

    def read(self, names):
        """{name: value} for the parameters that answered, or {} on timeout."""
        import rclpy
        future = self.get.call_async(self._get_request(names=list(names)))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.timeout_s)
        if not future.done() or future.result() is None:
            return {}
        values = {}
        for name, value in zip(names, future.result().values):
            if value.type == 4:          # PARAMETER_STRING
                values[name] = value.string_value
            elif value.type == 1:        # PARAMETER_BOOL
                values[name] = value.bool_value
        return values

    def write(self, name, value):
        """Set one parameter; returns (ok, reason). Does not block for long: the controller keeps running
        either way, and the status line shows what happened."""
        import rclpy
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        if isinstance(value, bool):
            parameter_value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
        else:
            parameter_value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=str(value))
        request = self._set_request(parameters=[Parameter(name=name, value=parameter_value)])
        future = self.set.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.timeout_s)
        if not future.done() or future.result() is None:
            return False, f'{self.name} did not answer'
        result = future.result().results[0]
        return result.successful, result.reason

    def reset_target(self):
        """Ask the driver to put the target back at its spawn pose. Returns (ok, message)."""
        return self.trigger(self.reset, RESET_SERVICE)

    def take_over(self):
        """Ask the driver for manual driving from where the target is. Returns (ok, message)."""
        return self.trigger(self.take, TAKE_OVER_SERVICE)

    def trigger(self, client, service):
        import rclpy
        if not client.service_is_ready():
            return False, f'{self.name} has no {service} service (rebuild the workspace?)'
        future = client.call_async(self._trigger_request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.timeout_s)
        if not future.done() or future.result() is None:
            return False, f'{self.name} did not answer'
        return future.result().success, future.result().message


def read_team(node, timeout_s=2.0):
    """The Sentry's team, from the metrics node ('red' when it does not answer)."""
    try:
        return DriverParameters(node, METRICS_NODE, timeout_s).read(['team']).get('team', 'red') or 'red'
    except Exception:
        return 'red'


def read_gimbal_mode(node, timeout_s=2.0):
    """The Type C emulator's mode, for the status block; '' when it does not answer."""
    try:
        return DriverParameters(node, EMULATOR_NODE, timeout_s).read(['mode']).get('mode', '')
    except Exception:
        return ''


# How long to wait for the rest of an escape sequence before a lone ESC counts as the Esc key.
ESC_WAIT_S = 0.05


def read_keys(fd):
    """The keys in what the terminal has sent (control.tokenize): characters, and the arrow keys by name.
    None when the terminal is gone. An escape sequence split across reads is completed first; ESC with
    nothing after it within ESC_WAIT_S is Esc."""
    from sentry_autoaim_sim.control import tokenize
    pending = ''
    keys = []
    while True:
        try:
            data = os.read(fd, 64).decode(errors='ignore')
        except OSError:
            data = ''
        if not data:
            return None if not keys and not pending else keys + tokenize(pending, final=True)[0]
        more, pending = tokenize(pending + data)
        keys += more
        if not pending:
            return keys
        ready, _, _ = select.select([fd], [], [], ESC_WAIT_S)
        if not ready:
            return keys + tokenize(pending, final=True)[0]


def redraw(lines, previous):
    """Draw the status block in place. Returns the number of lines drawn."""
    out = f'\033[{previous}A' if previous else ''
    for line in lines:
        out += '\033[2K' + line + '\n'
    sys.stdout.write(out)
    sys.stdout.flush()
    return len(lines)


def main():
    import rclpy
    import rclpy.parameter
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Int32, String
    from rclpy.utilities import remove_ros_args

    from sentry_autoaim_sim import control

    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--linear-speed', type=float, default=1.0)
    parser.add_argument('--yaw-rate', type=float, default=1.5)
    parser.add_argument('--boost', type=float, default=2.0)
    parser.add_argument('--rate', type=float, default=CONTROL_RATE_HZ)
    parser.add_argument('--shooter', action='store_true', help='enable manual practice Fire')
    parser.add_argument('--no-wait', action='store_true',
                        help='start even when aim_target_driver is not answering yet')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not sys.stdin.isatty():
        print('autoaim_control.py needs an interactive terminal (docker exec -it, or a terminal).',
              file=sys.stderr)
        return 1

    import termios
    import tty
    drive_logic = load_drive_logic()
    ownership = open(f'/tmp/arc_operator_{os.environ.get("ROS_DOMAIN_ID", "0")}.lock', 'a')
    try:
        fcntl.flock(ownership, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('Another ArcSim controller owns driving; close it first.', file=sys.stderr)
        return 1
    ownership.seek(0)
    ownership.truncate()
    ownership.write(str(os.getpid()))
    ownership.flush()
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    stopping = False
    def stop_on_signal(signum, frame):
        nonlocal stopping
        stopping = True
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop_on_signal)
    # Simulation time like every other node of the run (smoke_check.py checks use_sim_time on all of them);
    # the key loop itself runs on the wall clock (time.monotonic).
    node = rclpy.create_node('autoaim_control', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    sentry_pub = node.create_publisher(Twist, SENTRY_TOPIC, 10)
    target_pub = node.create_publisher(Twist, TARGET_TOPIC, 10)
    fire_pub = node.create_publisher(Int32, '/shooter/fire', 10)
    shooting = {'shots': 0, 'contacts': 0, 'last': ''}

    def shot_info(msg):
        if msg.data.startswith('sentry/small_shooter,'):
            shooting['shots'] += 1

    def attack_info(msg):
        if msg.data.startswith('sentry/small_shooter,'):
            shooting['contacts'] += 1
            from sentry_sim.shooting import impact_event
            event = impact_event(msg.data)
            shooting['last'] = (f"{event['kind']}: {event['robot'] or event['target']}"
                                + (f" plate {event['plate']}" if event['plate'] is not None else '')) if event else msg.data

    node.create_subscription(String, '/referee_system/shoot_info', shot_info, 50)
    node.create_subscription(String, '/referee_system/attack_info', attack_info, 50)
    driver = DriverParameters(node)

    print('connecting to the running auto-aim simulation ...', flush=True)
    if not driver.wait() and not args.no_wait:
        print(f'No {DRIVER_NODE} on ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")}.\n'
              'Start a simulation first, for example:\n'
              '  ./arc up scenarios/sentry_vs_opponent.yaml --detach',
              file=sys.stderr)
        node.destroy_node()
        rclpy.try_shutdown()
        return 1
    current = driver.read(['trajectory', 'paused'])
    state = control.ControlState(
        lambda: drive_logic(args.linear_speed, args.yaw_rate, args.boost),
        target_mode=control.mode_of_kind(current.get('trajectory', 'keyboard')),
        paused=bool(current.get('paused', False)), team=read_team(node))
    gimbal_mode = read_gimbal_mode(node)

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    period = 1.0 / args.rate
    last = time.monotonic()
    drawn = 0
    show_help = False

    def publish(publisher, velocity):
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = velocity
        publisher.publish(message)

    try:
        tty.setcbreak(fd)
        while rclpy.ok() and not stopping:
            ready, _, _ = select.select([fd], [], [], period)
            now = time.monotonic()
            if ready:
                keys = read_keys(fd)
                if keys is None:        # the terminal or the docker exec client went away
                    break
                action = None
                for key in keys:
                    if key == ' ':
                        fire_pub.publish(Int32(data=0))
                    if args.shooter and key.lower() == 'f':
                        fire_pub.publish(Int32(data=1))
                    action = state.press(key, now) or action
                if action == 'quit':
                    break
                if action == 'help':
                    show_help = not show_help
                if action == 'camera':
                    toggle_camera()
            for request in state.take_requests():
                if request[0] == control.PARAM:
                    _, name, value = request
                    ok, reason = driver.write(name, value)
                    if not ok:
                        state.message = f'{name} -> {value} refused: {reason}'
                elif request[0] == control.RESET_TARGET:
                    ok, reason = driver.reset_target()
                    state.message = reason if reason else state.message
                elif request[0] == control.TAKE_OVER:
                    ok, reason = driver.take_over()
                    if not ok:
                        state.message = f'take over refused: {reason}'
            if now - last >= period:
                velocities = state.step(now, now - last)
                last = now
                publish(sentry_pub, velocities[control.ACTOR_SENTRY])
                if velocities[control.ACTOR_TARGET] is not None:
                    publish(target_pub, velocities[control.ACTOR_TARGET])
                lines = state.status(gimbal_mode=gimbal_mode)
                lines.append(f"Projectiles: {shooting['shots']} fired, {shooting['contacts']} contacts; "
                             f"last: {shooting['last'] or 'none'}")
                if show_help:
                    lines += [''] + control.HELP.splitlines()
                drawn = redraw(lines, drawn)
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        # Never leave an actor driving: zero both, whatever mode the target is in.
        state.stop_all()
        for _ in range(3):
            fire_pub.publish(Int32(data=0))
            publish(sentry_pub, (0.0, 0.0, 0.0))
            publish(target_pub, (0.0, 0.0, 0.0))
            time.sleep(0.02)
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        print('\nboth robots stopped; the simulation keeps running', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
