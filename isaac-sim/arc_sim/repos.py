"""Fetch, inspect and re-pin the dependency repositories.

The manifests are vcstool `.repos` files, so `vcs import deps < arc.repos`
works as well. This module does the same with plain `git`, because vcstool is
not installed on every machine and `./arc bootstrap` must work on a fresh one.

Safety rules, because these are other teams' repositories:
  * a checkout with uncommitted changes is never touched;
  * nothing is ever committed or pushed to a dependency;
  * a dependency redirected with ARC_DEP_<NAME> is reported, never modified.
"""
import os
import re
import subprocess

import yaml

from . import paths

SHA = re.compile(r'^[0-9a-f]{40}$')


class ManifestError(ValueError):
    pass


def load(path):
    """{name: {'url': str, 'version': str}} from a .repos file."""
    with open(path, encoding='utf-8') as handle:
        data = yaml.safe_load(handle) or {}
    repos = data.get('repositories')
    if not isinstance(repos, dict) or not repos:
        raise ManifestError(f'{path}: no repositories')
    out = {}
    for name, entry in repos.items():
        if not isinstance(entry, dict) or entry.get('type') != 'git':
            raise ManifestError(f'{path}: {name} must be type: git')
        for key in ('url', 'version'):
            if not entry.get(key):
                raise ManifestError(f'{path}: {name} has no {key}')
        out[name] = {'url': str(entry['url']), 'version': str(entry['version'])}
    return out


def pins():
    """arc.repos, checked: every version must be a full SHA."""
    data = load(paths.PINS_FILE)
    for name, entry in data.items():
        if not SHA.match(entry['version']):
            raise ManifestError(f'arc.repos: {name} version must be a full 40-character '
                                f'commit SHA, not {entry["version"]!r}')
    return data


def tracking():
    """arc.tracking.repos, checked against arc.repos."""
    data = load(paths.TRACKING_FILE)
    pinned = pins()
    if set(data) != set(pinned):
        raise ManifestError('arc.tracking.repos and arc.repos list different repositories: '
                            f'{sorted(set(data) ^ set(pinned))}')
    for name in data:
        if data[name]['url'] != pinned[name]['url']:
            raise ManifestError(f'{name}: URL differs between arc.repos and arc.tracking.repos')
    return data


def _git(*args, cwd=None, check=True):
    return subprocess.run(('git',) + args, cwd=cwd, check=check,
                          capture_output=True, text=True)


def head(path):
    result = _git('rev-parse', 'HEAD', cwd=path, check=False)
    return result.stdout.strip() if result.returncode == 0 else None


def is_dirty(path):
    # Untracked build output (build_docker/, install_docker/) is not a reason
    # to refuse an update; modified tracked files are.
    result = _git('status', '--porcelain', '--untracked-files=no', cwd=path, check=False)
    return bool(result.stdout.strip())


def describe(name, entry):
    """One dependency's state, for `arc status` and `arc bootstrap`."""
    path = paths.dep(name)
    overridden = bool(os.environ.get(paths.env_name(name)))
    state = {'name': name, 'path': path, 'pin': entry['version'],
             'overridden': overridden, 'present': os.path.isdir(os.path.join(path, '.git'))
             or os.path.isfile(os.path.join(path, '.git'))}
    if state['present']:
        state['head'] = head(path)
        state['dirty'] = is_dirty(path)
        state['at_pin'] = state['head'] == entry['version']
    return state


def bootstrap(only=None, log=print):
    """Clone or update each dependency to its pin. Returns the failures."""
    failures = []
    os.makedirs(paths.DEPS_DIR, exist_ok=True)
    for name, entry in pins().items():
        if only and name not in only:
            continue
        path = paths.dep(name)
        if os.environ.get(paths.env_name(name)):
            state = describe(name, entry)
            if not state['present']:
                failures.append(f'{name}: {paths.env_name(name)} points at {path}, '
                                'which is not a git checkout')
                continue
            note = 'at the pin' if state['at_pin'] else (
                f'at {state["head"][:7]}, NOT the pin {entry["version"][:7]}')
            log(f'{name}: using your checkout {path} ({note}); left untouched')
            continue
        try:
            cloned = False
            if not os.path.exists(path):
                log(f'{name}: cloning {entry["url"]}')
                cloned = True
                # A blobless partial clone downloads file contents only for the
                # commits checked out. CV_Detection's full history is ~430 MB.
                try:
                    _git('clone', '--filter=blob:none', '--no-checkout', entry['url'], path)
                except subprocess.CalledProcessError:
                    # Leave nothing behind that the next run could mistake for
                    # a checkout.
                    if os.path.isdir(path) and not os.path.isdir(os.path.join(path, '.git')):
                        import shutil
                        shutil.rmtree(path, ignore_errors=True)
                    elif os.path.isdir(path) and head(path) is None:
                        import shutil
                        shutil.rmtree(path, ignore_errors=True)
                    raise
            elif not os.path.exists(os.path.join(path, '.git')):
                failures.append(f'{name}: {path} exists but is not a git checkout; '
                                'remove it and run bootstrap again.')
                continue
            elif is_dirty(path):
                failures.append(f'{name}: {path} has uncommitted changes; not touching it. '
                                'Commit, stash or remove them, then run bootstrap again.')
                continue
            # A --no-checkout clone has HEAD at the remote's default branch but
            # an empty working tree, so check out even when that is the pin.
            if cloned or head(path) != entry['version']:
                fetched = _git('cat-file', '-e', entry['version'] + '^{commit}',
                               cwd=path, check=False)
                if fetched.returncode != 0:
                    log(f'{name}: fetching')
                    _git('fetch', '--quiet', 'origin', cwd=path)
                _git('checkout', '--quiet', '--detach', entry['version'], cwd=path)
            log(f'{name}: at pin {entry["version"][:7]}')
        except subprocess.CalledProcessError as error:
            detail = (error.stderr or error.stdout or '').strip().splitlines()
            failures.append(f'{name}: {detail[-1] if detail else error}')
    return failures


def branch_heads(log=print, unreachable=None):
    """{name: sha} for each tracked branch head on the remote.

    Repositories that cannot be read are logged and, if given, appended to
    `unreachable`, so a caller never mistakes "could not check" for "current".
    """
    heads = {}
    for name, entry in tracking().items():
        result = _git('ls-remote', entry['url'], f'refs/heads/{entry["version"]}', check=False)
        line = result.stdout.strip().split('\n')[0] if result.returncode == 0 else ''
        if not line:
            log(f'{name}: could not read {entry["version"]} from {entry["url"]}')
            if unreachable is not None:
                unreachable.append(name)
            continue
        heads[name] = line.split()[0]
    return heads


def propose(write=False, log=print, unreachable=None):
    """Compare the pins with the tracked branch heads.

    Returns {name: (old, new)} for each repository that moved. With write=True
    the new SHAs are written into arc.repos, keeping its comments, so the
    change can be reviewed as a merge request. Nothing is committed here.
    """
    current = pins()
    moved = {n: (current[n]['version'], sha)
             for n, sha in branch_heads(log, unreachable).items()
             if sha != current[n]['version']}
    if write and moved:
        with open(paths.PINS_FILE, encoding='utf-8') as handle:
            lines = handle.read().split('\n')
        block = None
        for i, line in enumerate(lines):
            match = re.match(r'^  ([A-Za-z0-9_.-]+):\s*$', line)
            if match:
                block = match.group(1)
            elif block in moved and re.match(r'^    version:\s*[0-9a-f]{40}\s*$', line):
                lines[i] = f'    version: {moved[block][1]}'
        with open(paths.PINS_FILE, 'w', encoding='utf-8') as handle:
            handle.write('\n'.join(lines))
        pins()  # re-validate what was written
    return moved


def controls_snapshot(root):
    """Content identity of the actual editable inputs, including untracked files."""
    import hashlib
    from pathlib import Path
    root = Path(root).expanduser().resolve()
    if not head(str(root)):
        raise RuntimeError(f'Controls checkout is not a Git working tree: {root}')
    packages = {}
    for name in ('rm_decision_interfaces', 'ultraviolet_odin1_nav', 'ultraviolet_mission_manager', 'ultraviolet_referee_sim'):
        folder = root / 'ros_ws/src' / name
        if not (folder / 'package.xml').is_file():
            raise RuntimeError(f'Missing production package: {folder}')
        digest = hashlib.sha256()
        for path in sorted(folder.rglob('*')):
            if path.is_file() and not any(p in ('__pycache__', '.pytest_cache', '.git') for p in path.parts):
                digest.update(str(path.relative_to(folder)).encode() + b'\0' + path.read_bytes())
        packages[name] = digest.hexdigest()
    script = root / 'ros_ws/src/ultraviolet_odin1_nav/scripts/mcu_velocity_adapter.py'
    deployment = root / 'config/deployments/shanghai_sentry.yaml'
    return dict(path=str(root), head=head(str(root)), dirty=is_dirty(str(root)), packages=packages,
                adapter_sha256=hashlib.sha256(script.read_bytes()).hexdigest(),
                deployment_sha256=(hashlib.sha256(deployment.read_bytes()).hexdigest()
                                   if deployment.is_file() else None))


def controls_build_plan(current, previous):
    """Conservative downstream closure for the selected production Controls packages."""
    if not previous:
        return None  # first build includes ArcSim/CV dependencies too
    changed = {p for p, digest in current['packages'].items()
               if previous.get('packages', {}).get(p) != digest}
    if 'rm_decision_interfaces' in changed:
        changed.update(current['packages'])
    return sorted(changed)
