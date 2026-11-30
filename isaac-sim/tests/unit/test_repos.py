"""The dependency manifests."""
import unittest

from arc_sim import repos


class Manifests(unittest.TestCase):
    def test_every_pin_is_a_full_sha(self):
        for name, entry in repos.pins().items():
            self.assertRegex(entry['version'], r'^[0-9a-f]{40}$', name)

    def test_tracking_lists_the_same_repositories_and_urls(self):
        pins, tracking = repos.pins(), repos.tracking()
        self.assertEqual(set(pins), set(tracking))
        for name in pins:
            self.assertEqual(pins[name]['url'], tracking[name]['url'])

    def test_tracking_follows_branches_not_shas(self):
        for name, entry in repos.tracking().items():
            self.assertNotRegex(entry['version'], r'^[0-9a-f]{40}$', name)

    def test_the_production_repositories_are_listed(self):
        self.assertTrue({'controls_odin1_nav', 'CV_Detection'} <= set(repos.pins()))



import os  # noqa: E402
import shutil  # noqa: E402
import subprocess  # noqa: E402
import tempfile  # noqa: E402
from unittest import mock  # noqa: E402

from arc_sim import paths  # noqa: E402


def _git(*args, cwd=None):
    return subprocess.run(['git', '-c', 'user.name=t', '-c', 'user.email=t@t'] + list(args),
                          cwd=cwd, check=True, capture_output=True, text=True).stdout.strip()


class BootstrapAndPropose(unittest.TestCase):
    """bootstrap() and propose() against a local remote, with no network."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix='arc_repos_')
        self.remote = os.path.join(self.tmp, 'remote.git')
        work = os.path.join(self.tmp, 'work')
        _git('init', '-q', '--bare', '-b', 'main', self.remote)
        _git('clone', '-q', self.remote, work)
        _git('commit', '-q', '--allow-empty', '-m', 'one', cwd=work)
        self.first = _git('rev-parse', 'HEAD', cwd=work)
        _git('push', '-q', 'origin', 'HEAD:main', cwd=work)
        _git('commit', '-q', '--allow-empty', '-m', 'two', cwd=work)
        self.second = _git('rev-parse', 'HEAD', cwd=work)
        _git('push', '-q', 'origin', 'HEAD:main', cwd=work)
        url = 'file://' + self.remote
        self.pins = os.path.join(self.tmp, 'arc.repos')
        tracking = os.path.join(self.tmp, 'arc.tracking.repos')
        with open(self.pins, 'w') as handle:
            handle.write('# keep this comment\nrepositories:\n  dep:\n    type: git\n'
                         f'    url: {url}\n    # and this one\n    version: {self.first}\n')
        with open(tracking, 'w') as handle:
            handle.write(f'repositories:\n  dep:\n    type: git\n    url: {url}\n'
                         '    version: main\n')
        self.deps = os.path.join(self.tmp, 'deps')
        self.patches = [mock.patch.object(paths, 'PINS_FILE', self.pins),
                        mock.patch.object(paths, 'TRACKING_FILE', tracking),
                        mock.patch.object(paths, 'DEPS_DIR', self.deps)]
        for p in self.patches:
            p.start()

    def tearDown(self):
        for p in self.patches:
            p.stop()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def head(self):
        return _git('rev-parse', 'HEAD', cwd=os.path.join(self.deps, 'dep'))

    def test_bootstrap_checks_out_the_pin_not_the_branch(self):
        self.assertEqual(repos.bootstrap(log=lambda m: None), [])
        self.assertEqual(self.head(), self.first)

    def test_bootstrap_checks_out_a_pin_equal_to_the_remote_head(self):
        # A --no-checkout clone already has HEAD at the default branch tip, so a
        # pin equal to it used to leave an empty working tree, which the next
        # bootstrap reported as "uncommitted changes".
        work = os.path.join(self.tmp, 'work')
        with open(os.path.join(work, 'tracked.txt'), 'w') as handle:
            handle.write('content')
        _git('add', 'tracked.txt', cwd=work)
        _git('commit', '-q', '-m', 'three', cwd=work)
        tip = _git('rev-parse', 'HEAD', cwd=work)
        _git('push', '-q', 'origin', 'HEAD:main', cwd=work)
        with open(self.pins) as handle:
            text = handle.read().replace(self.first, tip)
        with open(self.pins, 'w') as handle:
            handle.write(text)
        self.assertEqual(repos.bootstrap(log=lambda m: None), [])
        self.assertEqual(self.head(), tip)
        self.assertTrue(os.path.isfile(os.path.join(self.deps, 'dep', 'tracked.txt')))
        self.assertEqual(repos.bootstrap(log=lambda m: None), [])

    def test_bootstrap_moves_to_a_new_pin_and_is_idempotent(self):
        repos.bootstrap(log=lambda m: None)
        repos.propose(write=True, log=lambda m: None)
        self.assertEqual(repos.bootstrap(log=lambda m: None), [])
        self.assertEqual(self.head(), self.second)
        self.assertEqual(repos.bootstrap(log=lambda m: None), [])

    def test_bootstrap_never_touches_local_changes(self):
        repos.bootstrap(log=lambda m: None)
        dep = os.path.join(self.deps, 'dep')
        with open(os.path.join(dep, 'tracked.txt'), 'w') as handle:
            handle.write('mine')
        _git('add', 'tracked.txt', cwd=dep)
        failures = repos.bootstrap(log=lambda m: None)
        self.assertEqual(len(failures), 1)
        self.assertIn('uncommitted changes', failures[0])
        self.assertTrue(os.path.exists(os.path.join(dep, 'tracked.txt')))

    def test_bootstrap_leaves_an_overridden_checkout_alone(self):
        mine = os.path.join(self.tmp, 'mine')
        _git('clone', '-q', self.remote, mine)
        logs = []
        with mock.patch.dict(os.environ, {'ARC_DEP_DEP': mine}):
            self.assertEqual(repos.bootstrap(log=logs.append), [])
        self.assertEqual(_git('rev-parse', 'HEAD', cwd=mine), self.second)
        self.assertTrue(any('left untouched' in m and 'NOT the pin' in m for m in logs))

    def test_propose_reports_and_rewrites_only_the_sha(self):
        moved = repos.propose(write=False, log=lambda m: None)
        self.assertEqual(moved, {'dep': (self.first, self.second)})
        with open(self.pins) as handle:
            self.assertIn(self.first, handle.read())
        repos.propose(write=True, log=lambda m: None)
        with open(self.pins) as handle:
            text = handle.read()
        self.assertIn(f'version: {self.second}', text)
        self.assertIn('# keep this comment', text)
        self.assertIn('# and this one', text)
        self.assertEqual(repos.propose(write=False, log=lambda m: None), {})

    def test_unreachable_remote_is_reported_not_called_current(self):
        shutil.rmtree(self.remote)
        unreachable = []
        self.assertEqual(repos.propose(log=lambda m: None, unreachable=unreachable), {})
        self.assertEqual(unreachable, ['dep'])

    def test_failed_clone_leaves_nothing_behind(self):
        shutil.rmtree(self.remote)
        failures = repos.bootstrap(log=lambda m: None)
        self.assertEqual(len(failures), 1)
        self.assertFalse(os.path.exists(os.path.join(self.deps, 'dep')))


class LocalControls(unittest.TestCase):
    def test_content_changes_select_only_affected_packages(self):
        import tempfile
        import subprocess
        from pathlib import Path
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            subprocess.run(['git', 'init', '-q', directory], check=True)
            subprocess.run(['git', '-C', directory, '-c', 'user.name=Test', '-c',
                            'user.email=test@example.invalid', 'commit', '-qm', 'fixture', '--allow-empty'], check=True)
            for name in ('rm_decision_interfaces', 'ultraviolet_odin1_nav', 'ultraviolet_mission_manager', 'ultraviolet_referee_sim'):
                folder = root / 'ros_ws/src' / name
                folder.mkdir(parents=True)
                (folder / 'package.xml').write_text('<package/>')
            adapter = root / 'ros_ws/src/ultraviolet_odin1_nav/scripts/mcu_velocity_adapter.py'
            adapter.parent.mkdir()
            adapter.write_text('speed = .2')
            deployment = root / 'config/deployments/shanghai_sentry.yaml'
            deployment.parent.mkdir(parents=True)
            deployment.write_text('mission: {goals: {}}')
            before = repos.controls_snapshot(root)
            self.assertIsNone(repos.controls_build_plan(before, None))
            self.assertEqual(repos.controls_build_plan(before, before), [])
            adapter.write_text('speed = .1')
            after = repos.controls_snapshot(root)
            self.assertNotEqual(before['adapter_sha256'], after['adapter_sha256'])
            self.assertEqual(repos.controls_build_plan(after, before), ['ultraviolet_odin1_nav'])
            deployment.write_text('mission: {goals: {objective: {x_m: 1}}}')
            configured = repos.controls_snapshot(root)
            self.assertNotEqual(after['deployment_sha256'], configured['deployment_sha256'])
            self.assertEqual(repos.controls_build_plan(configured, after), [])
            message = root / 'ros_ws/src/rm_decision_interfaces/New.msg'
            message.write_text('float64 value')
            changed = repos.controls_snapshot(root)
            self.assertEqual(set(repos.controls_build_plan(changed, after)), set(changed['packages']))
            self.assertEqual(adapter.read_text(), 'speed = .1')

    def test_missing_checkout_rejected(self):
        import tempfile
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(RuntimeError):
                repos.controls_snapshot(directory)


if __name__ == '__main__':
    unittest.main()
