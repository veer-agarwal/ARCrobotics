"""Which GPU overlay the ArcSim container needs on this host, and X display access.

Ported from controls_odin1_nav@e496d03 scripts/lib/targets.sh
(targets_detect_platform, targets_detect_gpu_mode) and scripts/lib/display.sh,
so arc does not depend on that repository's shell libraries.

  wsl      WSL2 with /dev/dxg: docker/gpu-wsl.yaml (Mesa d3d12, WSLg)
  runtime  Docker has the "nvidia" runtime registered: docker/gpu-runtime.yaml
  cdi      nvidia-ctk lists CDI GPU devices: docker/gpu-cdi.yaml
  macos    Docker Desktop on a Mac: docker/gpu-macos.yaml (Mesa llvmpipe;
           Docker Desktop passes no GPU into Linux containers)
  none     no GPU access: software rendering, lower real-time factor
"""
import os
import platform
import re
import shutil
import subprocess
import sys

from . import paths

# Overridable so tests can substitute a stand-in, like docker.DOCKER.
NVIDIA_CTK = os.environ.get('ARC_NVIDIA_CTK_BIN', 'nvidia-ctk')
XHOST = os.environ.get('ARC_XHOST_BIN') or (
    'xhost' if shutil.which('xhost') or sys.platform != 'darwin' else '/opt/X11/bin/xhost')
DOCKER_DIR = os.path.join(paths.REPO_ROOT, 'docker')
HOST_KINDS = ('linux', 'wsl', 'jetson', 'macos')
# Docker Desktop's name for the Mac, as seen from a container.
MAC_HOST = 'host.docker.internal'


def host_kind():
    """linux, wsl, jetson or macos. ARC_HOST_KIND overrides it (tests)."""
    override = os.environ.get('ARC_HOST_KIND')
    if override:
        if override not in HOST_KINDS:
            raise ValueError(f'ARC_HOST_KIND must be one of {", ".join(HOST_KINDS)}')
        return override
    if sys.platform == 'darwin':
        return 'macos'
    try:
        with open('/proc/version', encoding='utf-8') as handle:
            if 'microsoft' in handle.read().lower():
                return 'wsl'
    except OSError:
        pass
    if os.path.isfile('/etc/nv_tegra_release'):
        return 'jetson'
    return 'linux'


PMSET = os.environ.get('ARC_PMSET_BIN') or '/usr/bin/pmset'


def macos_power_warning():
    """Why a Mac will run the sim far below its usual speed, or ''.

    Low Power Mode throttles the CPUs that the Docker VM shares; on battery
    it starved the VM so long that readiness gates and checks timed out.
    """
    if host_kind() != 'macos':
        return ''
    try:
        settings = subprocess.run([PMSET, '-g'], capture_output=True, text=True, timeout=5).stdout
        battery = subprocess.run([PMSET, '-g', 'batt'], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ''
    low_power = bool(re.search(r'^\s*lowpowermode\s+1\b', settings, re.M))
    on_battery = "'Battery Power'" in battery
    if low_power:
        return ('Low Power Mode is on: macOS throttles the CPUs the Docker VM uses, and runs can '
                'stall for minutes. Turn it off (System Settings > Battery) and plug in.')
    if on_battery:
        return 'The Mac is on battery: plug in for normal simulation speed.'
    return ''


def gpu_mode(docker_cmd):
    """One of wsl, runtime, cdi, macos, none. docker_cmd is the argv prefix for Docker."""
    if host_kind() == 'macos':
        return 'macos'
    if host_kind() == 'wsl':
        return 'wsl' if os.path.exists('/dev/dxg') else 'none'
    result = subprocess.run(docker_cmd + ['info', '--format', '{{json .Runtimes}}'],
                            capture_output=True, text=True)
    if result.returncode == 0 and '"nvidia"' in result.stdout:
        return 'runtime'
    if shutil.which(NVIDIA_CTK):
        cdi = subprocess.run([NVIDIA_CTK, 'cdi', 'list'], capture_output=True, text=True)
        if cdi.returncode == 0 and 'nvidia.com/gpu' in cdi.stdout:
            return 'cdi'
    return 'none'


def compose_file(mode):
    return None if mode == 'none' else os.path.join(DOCKER_DIR, f'gpu-{mode}.yaml')


def container_display(display):
    """The DISPLAY a container should use for the host's display, or '' for none.

    Linux shares the X socket, so the value is unchanged. On a Mac the X server
    is XQuartz, reachable from Docker Desktop only over TCP: its DISPLAY looks
    like /private/tmp/com.apple.launchd.XXXX/org.xquartz:0, which becomes
    host.docker.internal:0 (XQuartz must allow network clients).
    """
    if not display or host_kind() != 'macos':
        return display or ''
    match = re.search(r':(\d+)(?:\.\d+)?$', display)
    return f'{MAC_HOST}:{match.group(1)}' if match else ''


def _grant_target(user):
    # XQuartz sees Docker Desktop's connections as coming from localhost.
    return 'localhost' if host_kind() == 'macos' else f'SI:localuser:{user}'


def display_access_open():
    """True when the X server already accepts local clients (WSLg, or access
    control disabled), so no xhost grant is needed."""
    if os.environ.get('WAYLAND_DISPLAY') and os.path.isdir('/mnt/wslg'):
        return True
    if not shutil.which(XHOST):
        return False
    result = subprocess.run([XHOST], capture_output=True, text=True)
    return result.returncode == 0 and result.stdout.startswith('access control disabled')


def grant_display(user):
    """Let the container (same uid) draw on the display. True if a grant was added."""
    if display_access_open():
        return False
    if not shutil.which(XHOST):
        if host_kind() == 'macos':
            raise RuntimeError('Gazebo and RViz windows on a Mac need XQuartz '
                               '(brew install --cask xquartz); see docs/MACOS.md')
        raise RuntimeError('Gazebo and RViz windows need the host xhost command '
                           '(sudo apt install x11-xserver-utils)')
    subprocess.run([XHOST, '+' + _grant_target(user)], capture_output=True, check=True)
    return True


def revoke_display(user):
    if shutil.which(XHOST):
        subprocess.run([XHOST, '-' + _grant_target(user)], capture_output=True)


# A ros_gz_bridge compiler job peaks near 3 GB. Below this much Docker VM
# memory, two jobs make a Mac's VM (no swap) thrash for hours.
MAC_TWO_JOB_BYTES = 8 * 1024 ** 3
_docker_memory = []


def docker_memory_bytes():
    """Memory of Docker's Linux VM (Docker or Rancher Desktop), or None. Cached."""
    if not _docker_memory:
        from . import docker
        try:
            result = subprocess.run(docker.command() + ['info', '--format', '{{.MemTotal}}'],
                                    capture_output=True, text=True, timeout=20)
            value = int(result.stdout.strip()) if result.returncode == 0 else None
        except (OSError, ValueError, subprocess.TimeoutExpired):
            value = None
        _docker_memory.append(value)
    return _docker_memory[0]


def build_jobs():
    """Bound compiler memory use; native ARM64 defaults to two compiler jobs, and
    a Mac with a small Docker VM to one."""
    default = 2 if platform.machine() in ('aarch64', 'arm64') else min(8, os.cpu_count() or 2)
    if 'ARC_BUILD_JOBS' not in os.environ and host_kind() == 'macos':
        memory = docker_memory_bytes()
        if memory is not None and memory < MAC_TWO_JOB_BYTES:
            default = 1
    value = os.environ.get('ARC_BUILD_JOBS', str(default))
    if not value.isdigit() or not 1 <= int(value) <= 64:
        raise ValueError('ARC_BUILD_JOBS must be an integer from 1 to 64')
    return str(int(value))


def environment_report():
    """Read-only host evidence; missing Jetson tools are reported, never inferred."""
    def read(path):
        try:
            with open(path, encoding='utf-8') as handle:
                return handle.read().strip().replace('\x00', '')
        except OSError:
            return None
    def command(argv):
        try:
            result = subprocess.run(argv, capture_output=True, text=True, timeout=10)
            return {'code': result.returncode, 'output': (result.stdout + result.stderr).strip()}
        except (OSError, subprocess.TimeoutExpired) as error:
            return {'error': str(error)}
    disk = shutil.disk_usage(paths.REPO_ROOT)
    return {'architecture': platform.machine(), 'kernel': platform.release(),
            'host_kind': host_kind(), 'os_release': read('/etc/os-release'),
            'l4t_release': read('/etc/nv_tegra_release'),
            'device_model': read('/proc/device-tree/model'),
            'memory': read('/proc/meminfo'), 'disk_free_bytes': disk.free,
            'build_jobs': build_jobs(),
            'nvidia_packages': command(['dpkg-query', '-W', 'nvidia-jetpack',
                'nvidia-l4t-core', 'nvidia-container-toolkit', 'libnvidia-container1']),
            'container_toolkit': command([NVIDIA_CTK, '--version']),
            'power_mode': command(['nvpmodel', '-q']),
            'tegrastats': command(['timeout', '3', 'tegrastats', '--interval', '1000'])}
