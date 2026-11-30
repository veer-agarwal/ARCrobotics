"""Forward a TCP port on this machine to a port inside the container, over `docker exec`.

The Mac's Docker VM publishes no ports from the sim container, and its OpenGL cannot
reach XQuartz (indirect GLX stops at OpenGL 1.4; RViz needs 1.5, Gazebo 3.3). So on a
Mac the Gazebo and RViz windows render inside the container on a virtual display and
are served over VNC on the container's loopback. This module carries that VNC
connection: the host side listens on 127.0.0.1 and runs one `docker exec -i` per
connection; the container side connects to the VNC server and copies bytes both ways.

    python3 -m arc_sim.stream_relay --listen 5901 -- docker exec -i arc-sim \
        python3 /arc/arc_sim/stream_relay.py --connect 5901        (on the host)
"""
import argparse
import os
import socket
import subprocess
import sys
import threading

# The repository is mounted here in the container (docker/compose.yaml).
SCRIPT = '/arc/arc_sim/stream_relay.py'
CHUNK = 65536


def _copy(read, write, done):
    try:
        while True:
            data = read(CHUNK)
            if not data:
                break
            write(data)
    except OSError:
        pass
    finally:
        done()


def connect(port, source=None, sink=None):
    """The container side: stdin to 127.0.0.1:port, and the reply to stdout."""
    source = source or sys.stdin.buffer
    sink = sink or sys.stdout.buffer
    peer = socket.create_connection(('127.0.0.1', port))

    def to_sink(data):
        sink.write(data)
        sink.flush()

    def close_peer():
        try:
            peer.shutdown(socket.SHUT_WR)
        except OSError:
            pass

    upstream = threading.Thread(target=_copy, args=(source.read1 if hasattr(source, 'read1')
                                                    else source.read, peer.sendall, close_peer),
                                daemon=True)
    upstream.start()
    _copy(peer.recv, to_sink, lambda: None)
    peer.close()


def serve(port, argv, ready=None):
    """The host side: for every connection to 127.0.0.1:port, one `argv` process."""
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind(('127.0.0.1', port))
    listener.listen(4)
    if ready:
        ready(listener.getsockname()[1])
    while True:
        client, _ = listener.accept()
        threading.Thread(target=_bridge, args=(client, argv), daemon=True).start()


def _bridge(client, argv):
    process = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                               stderr=subprocess.DEVNULL, bufsize=0)

    def close_stdin():
        try:
            process.stdin.close()
        except OSError:
            pass

    def to_client(data):
        client.sendall(data)

    threading.Thread(target=_copy, args=(client.recv, process.stdin.write, close_stdin),
                     daemon=True).start()
    _copy(process.stdout.read, to_client, lambda: None)
    client.close()
    if process.poll() is None:
        process.terminate()
    process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    side = parser.add_mutually_exclusive_group(required=True)
    side.add_argument('--connect', type=int, help='container side: the port to reach')
    side.add_argument('--listen', type=int, help='host side: the port to listen on')
    parser.add_argument('argv', nargs=argparse.REMAINDER,
                        help='host side: the command that reaches the container side')
    args = parser.parse_args()
    if args.connect is not None:
        connect(args.connect)
        # The stdin reader thread may still be blocked in read(). A normal exit
        # would finalize stdin under it, and Python aborts ("could not acquire
        # lock ... at interpreter shutdown"). Nothing is left to clean up.
        sys.stdout.flush()
        os._exit(0)
    argv = args.argv[1:] if args.argv[:1] == ['--'] else args.argv
    if not argv:
        parser.error('--listen needs the command after --')
    serve(args.listen, argv)


if __name__ == '__main__':
    main()
