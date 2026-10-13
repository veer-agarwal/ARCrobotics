#!/usr/bin/env python3
"""Check, or refresh, sources.lock.

    python3 scripts/check_sources.py            # exit 1 if any source changed
    python3 scripts/check_sources.py --update   # rewrite the lock

The assets under assets/ are generated from files in controls_odin1_nav.
sources.lock records the sha256 of each of those files and the commit they
came from. When a hash no longer matches, the committed assets may be stale;
this prints which files moved and the command that rebuilds them.

Plain Python 3. Needs neither Isaac Sim nor ROS.
"""
import argparse
import hashlib
import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..')))
from arc_isaac import paths  # noqa: E402


def _git(root, *args):
    try:
        return subprocess.run(('git', '-C', root) + args, check=True,
                              capture_output=True, text=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return ''


def snapshot():
    root = paths.controls_root()
    files = {}
    for name, rel in sorted(paths.SOURCES.items()):
        with open(paths.source(name), 'rb') as handle:
            digest = hashlib.sha256(handle.read()).hexdigest()
        files[name] = {
            'path': rel,
            'sha256': digest,
            # True when the file differs from the recorded commit, so the
            # commit alone would not reproduce it.
            'uncommitted': bool(_git(root, 'status', '--porcelain', '--', rel)),
        }
    return {
        'repository': 'controls_odin1_nav',
        'commit': _git(root, 'rev-parse', 'HEAD'),
        'branch': _git(root, 'rev-parse', '--abbrev-ref', 'HEAD'),
        'files': files,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--update', action='store_true')
    args = parser.parse_args()

    now = snapshot()
    if args.update:
        with open(paths.LOCK_FILE, 'w', encoding='utf-8') as handle:
            json.dump(now, handle, indent=2, sort_keys=True)
            handle.write('\n')
        print(f'wrote {paths.LOCK_FILE} at controls_odin1_nav '
              f'{now["commit"][:7]} ({len(now["files"])} files)')
        return 0

    if not os.path.exists(paths.LOCK_FILE):
        print('sources.lock is missing. Run scripts/build_assets.sh')
        return 1
    with open(paths.LOCK_FILE, encoding='utf-8') as handle:
        locked = json.load(handle)

    changed = [n for n in sorted(set(now['files']) | set(locked['files']))
               if now['files'].get(n, {}).get('sha256')
               != locked['files'].get(n, {}).get('sha256')]
    if changed:
        print('sources changed since the assets were built '
              f'(lock {locked["commit"][:7]}, now {now["commit"][:7]}):')
        for name in changed:
            print(f'  {name}: {paths.SOURCES.get(name, "(no longer listed)")}')
        print('rebuild with: scripts/build_assets.sh')
        return 1
    print(f'sources match the lock ({len(now["files"])} files, '
          f'controls_odin1_nav {locked["commit"][:7]})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
