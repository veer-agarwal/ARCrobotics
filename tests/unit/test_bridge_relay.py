"""arc_sim.bridge_relay and Launcher._bridge: the dashboard bridge from where ./arc runs,
directly when the container's loopback is reachable (Linux), through `docker exec`
when it is refused (Docker Desktop on WSL2)."""
import http.server
import io
import json
import os
import socket
import sys
import threading
import unittest
import urllib.error
from unittest.mock import patch

from arc_sim import bridge_relay, paths

RELAY = os.path.join(paths.REPO_ROOT, 'arc_sim', 'bridge_relay.py')


class StandInBridge:
    """GET /state and /camera.jpg, POST echoes its JSON, anything else 404."""

    def __init__(self):
        class Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def reply(self, code, body, kind='application/json'):
                self.send_response(code)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path == '/state':
                    self.reply(200, b'{"sim_time": 1.5}')
                elif self.path == '/camera.jpg':
                    self.reply(200, b'\xff\xd8\x00jpeg\xff\xd9', 'image/jpeg')
                else:
                    self.reply(404, b'{"error": "no"}')

            def do_POST(self):
                body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
                self.reply(200, json.dumps({'got': body}).encode())

        self.server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


def closed_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


class Relay(unittest.TestCase):
    def setUp(self):
        self.bridge = StandInBridge()
        self.addCleanup(self.bridge.close)

    def relay(self, port):
        relay = bridge_relay.Relay([sys.executable, '-u', RELAY, '--port', str(port)])
        self.addCleanup(relay.close)
        return relay

    def test_serve_answers_every_request_line(self):
        requests = [dict(path='/state'), dict(path='/referee', body={'action': 'start'}),
                    dict(path='/nothing'), 'not json']
        source = io.StringIO('\n'.join(r if isinstance(r, str) else json.dumps(r) for r in requests) + '\n')
        sink = io.StringIO()
        bridge_relay.serve(self.bridge.port, source, sink)
        replies = [json.loads(line) for line in sink.getvalue().splitlines()]
        self.assertEqual([r.get('status') for r in replies], [200, 200, 404, None])
        self.assertIn('error', replies[3])

    def test_requests_go_through_one_relay_process(self):
        relay = self.relay(self.bridge.port)
        self.assertEqual(relay.request('/state'), (200, b'{"sim_time": 1.5}', 'application/json'))
        process = relay.process
        status, body, kind = relay.request('/camera.jpg', timeout=2.0)
        self.assertEqual((status, body, kind), (200, b'\xff\xd8\x00jpeg\xff\xd9', 'image/jpeg'))
        status, body, _ = relay.request('/referee', body={'action': 'set', 'field': 'hp', 'value': 100})
        self.assertEqual(json.loads(body), {'got': {'action': 'set', 'field': 'hp', 'value': 100}})
        self.assertEqual(relay.request('/nothing')[0], 404)
        self.assertIs(relay.process, process)

    def test_a_relay_that_exited_is_started_again(self):
        relay = self.relay(self.bridge.port)
        relay.request('/state')
        relay.process.kill()
        relay.process.wait()
        self.assertEqual(relay.request('/state')[0], 200)

    def test_an_unreachable_bridge_is_an_error(self):
        with self.assertRaises(OSError):
            self.relay(closed_port()).request('/state')

    def test_close_stops_the_relay(self):
        relay = self.relay(self.bridge.port)
        relay.request('/state')
        process = relay.process
        relay.close()
        self.assertIsNotNone(process.poll())

    def test_refused_means_nothing_listens(self):
        with self.assertRaises(OSError) as raised:
            bridge_relay.fetch(closed_port(), '/state')
        self.assertTrue(bridge_relay.refused(raised.exception))
        self.assertFalse(bridge_relay.refused(urllib.error.URLError(TimeoutError('slow'))))


class LauncherRoute(unittest.TestCase):
    """Directly while that works; through one relay per run once it is refused."""

    def setUp(self):
        from arc_sim.launcher import Launcher
        self.run = '/tmp/test-run-a'
        state = {'backend': 'gazebo', 'state': 'ready', 'bridge': {'ok': True}}
        for target, kwargs in (('arc_sim.cli.runs.current', dict(side_effect=lambda: self.run)),
                               ('arc_sim.cli.runs.read', dict(return_value=state)),
                               ('arc_sim.cli.docker.command', dict(return_value=['docker']))):
            patcher = patch(target, **kwargs)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.relays = []
        test = self

        class FakeRelay:
            def __init__(self, argv):
                self.argv, self.closed, self.requests = argv, False, []
                test.relays.append(self)

            def request(self, path, body=None, timeout=1.0):
                self.requests.append(path)
                return 200, b'{"via": "relay"}', 'application/json'

            def close(self):
                self.closed = True

        patcher = patch('arc_sim.bridge_relay.Relay', FakeRelay)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.launcher = Launcher()

    def test_direct_when_the_port_answers(self):
        with patch('arc_sim.bridge_relay.fetch', return_value=(200, b'{}', 'application/json')) as fetch:
            self.assertEqual(self.launcher._bridge('/state')[0][0], 200)
        fetch.assert_called_once()
        self.assertEqual(self.relays, [])

    def test_refused_switches_the_run_to_the_relay(self):
        from arc_sim.backends import gazebo
        refused = urllib.error.URLError(ConnectionRefusedError(111, 'Connection refused'))
        with patch('arc_sim.bridge_relay.fetch', side_effect=refused) as fetch:
            for _ in range(3):
                response, reason = self.launcher._bridge('/state')
                self.assertEqual(response[1], b'{"via": "relay"}', reason)
            self.assertEqual(fetch.call_count, 1)
            self.assertEqual(len(self.relays), 1)
            self.assertEqual(self.relays[0].argv, [
                'docker', 'exec', '-i', gazebo.CONTAINER, 'python3', '-u', bridge_relay.SCRIPT,
                '--port', str(gazebo.BRIDGE_PORT)])
            # A new run tries directly again and replaces the old relay.
            self.run = '/tmp/test-run-b'
            self.launcher._bridge('/state')
            self.assertEqual(fetch.call_count, 2)
            self.assertTrue(self.relays[0].closed)
            self.assertEqual(len(self.relays), 2)

    def test_a_slow_bridge_is_not_a_reason_to_relay(self):
        slow = urllib.error.URLError(TimeoutError('timed out'))
        with patch('arc_sim.bridge_relay.fetch', side_effect=slow):
            response, reason = self.launcher._bridge('/state')
        self.assertIsNone(response)
        self.assertIn('does not answer', reason)
        self.assertEqual(self.relays, [])


if __name__ == '__main__':
    unittest.main()
