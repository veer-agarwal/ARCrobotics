"""How to call Docker on this machine, and how to start the backend so its own
Docker calls work.

arc uses plain `docker` when `docker info` works for the user, otherwise
`sudo docker`. The simulator itself (`docker compose run`) is started in the
background, so when sudo is needed arc must make sure that sudo succeeds
without anyone typing a password.

Why that is subtle: sudo (1.9, Ubuntu's default `timestamp_type=tty`) caches a
password per terminal. A process cut off from the user's terminal, for example
one started in a new session, has no cached login and nowhere to ask, and fails
with "sudo: a terminal is required to read the password".

So, in order, before anything is spawned:
  1. decide once whether Docker needs sudo here;
  2. if it does, authenticate in the foreground (`sudo -v`), which needs a
     terminal;
  3. prove it: start `sudo -n docker info` exactly the way the backend will be
     started (spawn_background) and require it to pass. If it does not, stop
     with a clear message instead of launching Gazebo and failing later.

spawn_background keeps the child in the user's session (so it shares the
terminal, and with it the sudo login) but in its own process group (so Ctrl+C
reaches only arc, and `arc down` can stop the backend with one signal).
"""
import os
import shutil
import subprocess
import sys
import tempfile

from . import paths

# The host binaries arc calls. Overridable so tests can substitute stand-ins
# by absolute path instead of relying on PATH order; with them set, nothing in
# arc calls the real docker, sudo or nvidia-smi.
DOCKER = os.environ.get('ARC_DOCKER_BIN', 'docker')
SUDO = os.environ.get('ARC_SUDO_BIN', 'sudo')
NVIDIA_SMI = os.environ.get('ARC_NVIDIA_SMI_BIN', 'nvidia-smi')

_state = {'needs_sudo': None, 'granted': False}

def installed():
    return shutil.which(DOCKER) is not None


def usable_without_sudo():
    if not installed():
        return False
    return subprocess.run([DOCKER, 'info'], capture_output=True).returncode == 0


def needs_sudo():
    """Decided once per command: does the user need sudo to reach Docker?"""
    if _state['needs_sudo'] is None:
        _state['needs_sudo'] = installed() and not usable_without_sudo()
    return _state['needs_sudo']


def command(env=None):
    """argv prefix for arc's own Docker calls.

    With sudo it is `sudo -n`: arc's own calls must never stop to ask for a
    password where nobody sees the prompt. ensure_access() has already
    authenticated; if that login has expired, the call fails visibly instead.

    env (for `docker compose`, which reads variables from its environment) is
    passed on the command line through `env`, because sudo resets the
    environment. The background probe checks exactly this form.
    """
    prefix = ['env'] + [f'{k}={v}' for k, v in sorted(env.items())] if env else []
    if needs_sudo():
        return [SUDO, '-n'] + prefix + [DOCKER]
    return prefix + [DOCKER]


def _sudo_cached():
    return subprocess.run([SUDO, '-n', 'true'], capture_output=True).returncode == 0


def ensure_access(log=print):
    """Authenticate in the foreground if Docker needs sudo. True when usable."""
    if _state['granted']:
        return True
    if not installed():
        log('Docker is not installed. See QUICKSTART.md, "What you need".')
        return False
    if not needs_sudo():
        _state['granted'] = True
        return True
    if _sudo_cached():
        _state['granted'] = True
        return True
    if not sys.stdin.isatty():
        log('Docker needs sudo on this machine, and arc is not running in a terminal, so it '
            'cannot ask for your password. Run sudo -v and ./arc from the same terminal.')
        return False
    log('Docker needs sudo on this machine. Enter your password in this terminal once.')
    _state['granted'] = subprocess.run([SUDO, '-v']).returncode == 0
    return _state['granted']


def refresh_access():
    """Before a late Docker call (e.g. stopping after a long run): re-authenticate
    in the foreground if the sudo login expired. Harmless without sudo."""
    if needs_sudo() and not _sudo_cached() and sys.stdin.isatty():
        subprocess.run([SUDO, '-v'])


def spawn_background(argv, log_path, env=None):
    """Start argv on a pseudo-terminal, logging to log_path, as the backend runs.

    Same session as arc (keeps the user's terminal, so a cached sudo login is
    valid inside), own process group (Ctrl+C reaches only arc; one killpg stops
    the backend). preexec_fn=os.setpgrp rather than process_group=0 because the
    AGX images run Python 3.10.
    """
    return subprocess.Popen(
        [sys.executable, '-m', 'arc_sim.ptyrun', log_path, '--'] + [str(a) for a in argv],
        stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        env=dict(os.environ, PYTHONPATH=paths.REPO_ROOT, **(env or {})),
        preexec_fn=os.setpgrp)


def background_access_problem(timeout=30):
    """None if Docker will work from a background process; else why not.

    Runs the same privileged call the backend makes (`sudo -n env ... docker`),
    started by spawn_background exactly as the backend will be.
    """
    if not needs_sudo():
        return None
    with tempfile.NamedTemporaryFile('r', suffix='.log') as log:
        probe = spawn_background([SUDO, '-n', 'env', DOCKER, 'info'], log.name)
        try:
            code = probe.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(probe.pid, 9)
            return f'`sudo -n docker info` did not finish within {timeout} s'
        output = log.read().strip()
    if code == 0:
        return None
    reason = output.splitlines()[-1] if output else f'exit code {code}'
    return f'`sudo -n docker info` from the background failed: {reason}'


def gpu_problem():
    """A plain explanation if the NVIDIA driver cannot serve containers, else None.

    Docker's NVIDIA runtime fails with a long OCI error when the loaded kernel
    module and the installed driver libraries differ (after a driver update
    without a reboot). Catch that before starting anything. Machines without
    nvidia-smi, such as a Jetson, skip this check.
    """
    if shutil.which(NVIDIA_SMI) is None:
        return None
    result = subprocess.run([NVIDIA_SMI, '-L'], capture_output=True, text=True)
    if result.returncode == 0:
        return None
    text = (result.stdout + result.stderr).strip()
    if 'version mismatch' in text:
        return ('The NVIDIA driver was updated but the old kernel module is still loaded '
                '(nvidia-smi: "Driver/library version mismatch"). Docker cannot use the GPU '
                'until you reboot. Reboot, then run this command again.')
    return f'nvidia-smi fails, so Docker cannot use the GPU: {text.splitlines()[-1]}'


class DockerQueryError(RuntimeError):
    pass


def container_running(name):
    """True or False. Raises DockerQueryError if Docker could not be asked.

    It used to treat any output as "running", so an error message printed by a
    failed `sudo -n docker ps` read as a running container, and a failed query
    read as "nothing running". Neither may be guessed.
    """
    result = subprocess.run(command() + ['ps', '--quiet', '--filter', f'name=^{name}$'],
                            capture_output=True, text=True)
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip().splitlines()
        raise DockerQueryError(f'could not ask Docker whether {name} is running: '
                               f'{detail[-1] if detail else f"exit code {result.returncode}"}')
    ids = result.stdout.split()
    if any(not all(c in '0123456789abcdef' for c in i) for i in ids):
        raise DockerQueryError(f'unexpected `docker ps` output: {result.stdout.strip()[:120]}')
    return bool(ids)


def image_exists(ref):
    return subprocess.run(command() + ['image', 'inspect', ref],
                          capture_output=True).returncode == 0
