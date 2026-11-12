#!/usr/bin/env bash
# Build/install the XML executor and run its focused tests in the existing image.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
if ! docker info >/dev/null 2>&1; then sudo -v; fi
python3 - <<'PY'
import subprocess
from arc_sim import docker
from arc_sim.backends import gazebo

if docker.container_running(gazebo.CONTAINER):
    raise SystemExit('Stop Simulation and close its launcher before rebuilding the strategy executor.')
command = '''
set -e
colcon --log-base /arc/workspace/log build --executor sequential \
  --build-base /arc/workspace/build --install-base /arc/workspace/install \
  --symlink-install --base-paths /arc/simulation --packages-select sentry_sim \
  --cmake-args -DBUILD_TESTING=ON
source /arc/workspace/install/setup.bash
cd /arc/workspace/build/sentry_sim
ctest --output-on-failure -R '^test_strategy'
touch /arc/workspace/.arc-sim-source-built
'''
argv = gazebo.compose(docker.command(gazebo.compose_env(None)))
argv += ['run', '--rm', '--no-deps', gazebo.SERVICE, 'bash', '-c', command]
subprocess.run(argv, check=True)
print('XML strategy executor installed and focused tests passed. Restart ./arc for Match Autonomy.')
PY
