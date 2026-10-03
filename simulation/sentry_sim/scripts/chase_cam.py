#!/usr/bin/env python3
"""Camera modes for the Gazebo GUI: third-person chase, first-person, free.

Modes (state kept in /tmp/sentry_chase_cam: first line = mode name)
  third   Gazebo GUI follows "sentry" from a fixed offset in the robot frame (default -2.5 m behind,
          1.2 m up), so the view stays behind the robot and swings round when it turns.
  first   GUI follow off + a first-person window showing the robot camera (/camera/image) via
          `ros2 run rqt_image_view rqt_image_view /camera/image`. The window is a detached child;
          its PID is stored on the second line of the state file and it is killed when leaving the
          mode. Needs the sim launched with the camera (with_camera defaults to true with the GUI).
          With --gz-track the gz-sim 8 `/gui/track` service (gz.msgs.CameraTrack, FOLLOW_LOOK_AT
          from a point on the turret) is tried first and rqt is only the fallback. The CameraTrack
          field names are not verified here, so this is off by default.
  free    follow off, no window (the normal Gazebo camera).

  chase_cam.py                       third mode (follow sentry)
  chase_cam.py --mode first          pick a mode explicitly
  chase_cam.py --cycle               third -> first -> free -> third ...   (bound to V in the teleop)
  chase_cam.py --toggle              third <-> free
  chase_cam.py --off                 same as --mode free
  chase_cam.py --offset -3 0 1.5     further back / higher (third mode)

Needs a running `gz sim` with the GUI open. ROS is needed only for the rqt window in first mode.
"""
import argparse
import os
import signal
import subprocess
import sys
import time

STATE_FILE = '/tmp/sentry_chase_cam'
MODES = ['third', 'first', 'free']
FIRST_PERSON_OFFSET = (0.15, 0.0, 0.62)   # robot frame: on the turret, just ahead of the yaw axis
RQT_CMD = ['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/camera/image']


def gz_service(name, reqtype, reptype, req, timeout_ms=2000):
    cmd = ['gz', 'service', '-s', name, '--reqtype', reqtype, '--reptype', reptype,
           '--timeout', str(timeout_ms), '--req', req]
    try:
        r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    except OSError as e:  # gz not on PATH
        return False, str(e)
    return r.returncode == 0 and 'true' in r.stdout.lower(), (r.stdout + r.stderr).strip()


# ---- state file -------------------------------------------------------------------------------
def read_state():
    """Return (mode, rqt_pid or None). Missing / unreadable file = free, no window."""
    try:
        with open(STATE_FILE) as f:
            lines = [ln.strip() for ln in f.read().splitlines()]
    except OSError:
        return 'free', None
    mode = lines[0] if lines and lines[0] in MODES else 'free'
    if mode == 'free' and lines and lines[0] == 'sentry':
        mode = 'third'   # state file written by the pre-v0.5 script (held the target name)
    pid = None
    if len(lines) > 1:
        try:
            pid = int(lines[1])
        except ValueError:
            pid = None
    return mode, pid


def write_state(mode, pid=None):
    try:
        with open(STATE_FILE, 'w') as f:
            f.write(mode + '\n')
            if pid:
                f.write(str(pid) + '\n')
    except OSError as e:
        print(f'chase cam: could not write {STATE_FILE}: {e}', file=sys.stderr)


# ---- gz GUI follow ---------------------------------------------------------------------------
def follow(target, offset, retries=20, delay=1.0):
    """Start following. Retries while the GUI / model is still coming up."""
    out = ''
    for _ in range(max(1, retries)):
        ok, out = gz_service('/gui/follow', 'gz.msgs.StringMsg', 'gz.msgs.Boolean',
                             f'data: "{target}"')
        if ok:
            gz_service('/gui/follow/offset', 'gz.msgs.Vector3d', 'gz.msgs.Boolean',
                       f'x: {offset[0]} y: {offset[1]} z: {offset[2]}')
            return True
        time.sleep(delay)
    print(f'chase cam: could not start following {target} ({out})', file=sys.stderr)
    return False


def unfollow():
    ok, out = gz_service('/gui/follow', 'gz.msgs.StringMsg', 'gz.msgs.Boolean', 'data: ""')
    if not ok:
        print(f'chase cam: could not stop following ({out})', file=sys.stderr)
    return ok


def gz_track_first_person(target, offset):
    """Optional gz-sim 8 /gui/track attempt (gz.msgs.CameraTrack). Field names unverified; returns ok."""
    req = ('track_mode: FOLLOW_LOOK_AT follow_target: "%s" follow_offset {x: %g y: %g z: %g} '
           'track_target: "%s" track_offset {x: 1.0 y: 0 z: 0} follow_pgain: 1.0 track_pgain: 1.0'
           % (target, offset[0], offset[1], offset[2], target))
    ok, out = gz_service('/gui/track', 'gz.msgs.CameraTrack', 'gz.msgs.Boolean', req)
    if not ok:
        print(f'chase cam: /gui/track not available or rejected ({out}); using rqt_image_view',
              file=sys.stderr)
    return ok


# ---- first-person window ----------------------------------------------------------------------
def start_rqt():
    """Spawn rqt_image_view on /camera/image in its own session; returns the pid or None."""
    try:
        p = subprocess.Popen(RQT_CMD, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             stdin=subprocess.DEVNULL, start_new_session=True)
    except OSError as e:
        print(f'chase cam: could not start rqt_image_view ({e}); is ROS sourced and '
              'ros-humble-rqt-image-view installed?', file=sys.stderr)
        return None
    return p.pid


def kill_rqt(pid):
    if not pid:
        return
    for fn in (lambda: os.killpg(pid, signal.SIGTERM), lambda: os.kill(pid, signal.SIGTERM)):
        try:
            fn()
        except Exception:
            pass


# ---- mode switching ---------------------------------------------------------------------------
def set_mode(mode, target, offset, retries, gz_track=False):
    """Switch to `mode`, cleaning up the previous one. Returns True on success."""
    prev, pid = read_state()
    if prev == 'first' and mode != 'first':
        kill_rqt(pid)
        pid = None

    if mode == 'third':
        ok = follow(target, offset, retries)
        if ok:
            write_state('third')
            print(f'camera mode: third  (following {target} at offset {tuple(offset)})')
        return ok

    if mode == 'first':
        if prev == 'first' and pid:
            print('camera mode: first  (already active)')
            return True
        unfollow()
        used_track = gz_track and gz_track_first_person(target, FIRST_PERSON_OFFSET)
        new_pid = None if used_track else start_rqt()
        write_state('first', new_pid)
        how = 'gz /gui/track' if used_track else (
            f'rqt_image_view /camera/image, pid {new_pid}' if new_pid else 'no window; rqt failed')
        print(f'camera mode: first  ({how})')
        return used_track or new_pid is not None

    # free
    ok = unfollow()
    write_state('free')
    print('camera mode: free')
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--target', default='sentry', help='model name to follow')
    ap.add_argument('--offset', nargs=3, type=float, default=[-2.5, 0.0, 1.2],
                    metavar=('X', 'Y', 'Z'), help='third-person camera offset in the robot frame (m); -x is behind')
    ap.add_argument('--mode', choices=MODES, default=None, help='pick a mode (default: third)')
    ap.add_argument('--cycle', action='store_true', help='next mode: third -> first -> free -> third')
    ap.add_argument('--toggle', action='store_true', help='third <-> free')
    ap.add_argument('--off', action='store_true', help='same as --mode free')
    ap.add_argument('--gz-track', action='store_true',
                    help='first mode: try the gz-sim 8 /gui/track service (gz.msgs.CameraTrack) before rqt_image_view')
    ap.add_argument('--retries', type=int, default=20, help='attempts while waiting for the GUI (third mode)')
    # launch_ros appends --ros-args ...; ignore it like wasd_teleop.py and demo_drive.py do.
    a, _ros_args = ap.parse_known_args()

    current, _ = read_state()
    if a.cycle:
        mode = MODES[(MODES.index(current) + 1) % len(MODES)]
    elif a.toggle:
        mode = 'free' if current == 'third' else 'third'
    elif a.off:
        mode = 'free'
    elif a.mode:
        mode = a.mode
    else:
        mode = 'third'

    ok = set_mode(mode, a.target, a.offset, a.retries, gz_track=a.gz_track)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
