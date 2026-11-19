"""Reach the dashboard bridge when its port cannot be reached from where ./arc runs.

The bridge (simulation/arc_dashboard/dashboard_bridge.py) listens on 127.0.0.1 in the
container, which uses host networking. On Linux that is this machine's loopback. With
Docker Desktop on WSL2 the container's host is Docker's own VM, and the launcher in WSL
gets "connection refused": no live map, POV, referee or HP input. The bridge stays on
loopback (its control endpoints have no token). The launcher reaches it through one
long-lived `docker exec -i` instead: this module, run in the container, reads one JSON
request per line on stdin, makes it to the bridge, and writes one JSON reply per line.

    python3 /arc/arc_sim/bridge_relay.py --port 8767        (in the container)
"""
import argparse
import base64
import json
import select
import subprocess
import sys
import threading
import urllib.error
import urllib.request

# The repository is mounted here in the container (docker/compose.yaml).
SCRIPT = '/arc/arc_sim/bridge_relay.py'


class Reply(tuple):
    """(status, body bytes, content type), as before, plus what the bridge sent beside a camera
    frame: `pov`, the X-Arc-Pov header (the detection boxes of that frame), or None."""
    pov = None

    def __new__(cls, status, body, kind, pov=None):
        reply = super().__new__(cls, (status, body, kind))
        reply.pov = pov
        return reply


def fetch(port, path, body=None, timeout=1.0):
    """(status, body bytes, content type) from the bridge on 127.0.0.1; raises OSError."""
    request = urllib.request.Request(
        f'http://127.0.0.1:{port}{path}', data=None if body is None else json.dumps(body).encode(),
        headers={} if body is None else {'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return Reply(response.status, response.read(), response.headers.get('Content-Type', 'application/json'),
                         response.headers.get('X-Arc-Pov'))
    except urllib.error.HTTPError as error:
        return Reply(error.code, error.read(), 'application/json')


def refused(error):
    """True when nothing listens on the port (the WSL2 case), not when the bridge is slow."""
    return isinstance(getattr(error, 'reason', error), ConnectionRefusedError)


def serve(port, source, sink):
    """The container side: one reply line for every request line."""
    for line in source:
        try:
            request = json.loads(line)
            answer = fetch(port, request['path'], request.get('body'), float(request.get('timeout', 1.0)))
            status, data, kind = answer
            reply = dict(status=status, type=kind, body=base64.b64encode(data).decode())
            if answer.pov:
                reply['pov'] = answer.pov
        except (OSError, ValueError, KeyError, TypeError) as error:
            reply = dict(error=str(error) or type(error).__name__)
        sink.write(json.dumps(reply) + '\n')
        sink.flush()


class Relay:
    """The launcher side: one relay process, one request at a time (the bridge answers in
    milliseconds). A request that gets no answer in time restarts the relay, so a late
    reply can never be read as the answer to the next request."""

    def __init__(self, argv):
        self.argv, self.process, self.lock = list(argv), None, threading.Lock()

    def request(self, path, body=None, timeout=1.0):
        with self.lock:
            if self.process is None or self.process.poll() is not None:
                self.process = subprocess.Popen(self.argv, stdin=subprocess.PIPE,
                                                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            line = b''
            try:
                self.process.stdin.write((json.dumps(dict(path=path, body=body, timeout=timeout))
                                          + '\n').encode())
                self.process.stdin.flush()
                # The first request also waits for `docker exec` to start.
                ready, _, _ = select.select([self.process.stdout], [], [], timeout + 5.0)
                if ready:
                    line = self.process.stdout.readline()
            except OSError:
                pass
            if not line:
                self._close()
                raise OSError('the bridge relay did not answer')
        try:
            reply = json.loads(line)
        except ValueError:             # not a reply: the relay or the container died mid-line
            raise OSError('the bridge relay gave no usable answer')
        if 'error' in reply:
            raise OSError(reply['error'])
        return Reply(reply['status'], base64.b64decode(reply['body']), reply['type'], reply.get('pov'))

    def _close(self):
        if self.process is not None:
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    self.process.kill()
            self.process = None

    def close(self):
        with self.lock:
            self._close()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, required=True)
    serve(parser.parse_args().port, sys.stdin, sys.stdout)


if __name__ == '__main__':
    main()
