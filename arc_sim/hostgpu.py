"""Which GPU overlay the ArcSim container needs on this host, and X display access.

Ported from controls_odin1_nav@e496d03 scripts/lib/targets.sh
(targets_detect_platform, targets_detect_gpu_mode) and scripts/lib/display.sh,
so arc does not depend on that repository's shell libraries.

  wsl      WSL2 with /dev/dxg: docker/gpu-wsl.yaml (Mesa d3d12, WSLg)
  runtime  Docker has the "nvidia" runtime registered: docker/gpu-runtime.yaml
  cdi      nvidia-ctk lists CDI GPU devices: docker/gpu-cdi.yaml
  none     no GPU access: software rendering, lower real-time factor
"""
import os
import platform
import shutil
import subprocess

from . import paths

# Overridable so tests can substitute a stand-in, like docker.DOCKER.
NVIDIA_CTK = os.environ.get('ARC_NVIDIA_CTK_BIN', 'nvidia-ctk')
XHOST = os.environ.get('ARC_XHOST_BIN', 'xhost')
DOCKER_DIR = os.path.join(paths.REPO_ROOT, 'docker')


def host_kind():
    try:
        with open('/proc/version', encoding='utf-8') as handle:
            if 'microsoft' in handle.read().lower():
                return 'wsl'
    except OSError:
        pass
    if os.path.isfile('/etc/nv_tegra_release'):
        return 'jetson'
    return 'linux'


def gpu_mode(docker_cmd):
    """One of wsl, runtime, cdi, none. docker_cmd is the argv prefix for Docker."""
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
        raise RuntimeError('Gazebo and RViz windows need the host xhost command '
                           '(sudo apt install x11-xserver-utils)')
    subprocess.run([XHOST, f'+SI:localuser:{user}'], capture_output=True, check=True)
    return True


def revoke_display(user):
    if shutil.which(XHOST):
        subprocess.run([XHOST, f'-SI:localuser:{user}'], capture_output=True)


def build_jobs():
    """Bound compiler memory use; native ARM64 defaults to two compiler jobs."""
    default = 2 if platform.machine() in ('aarch64', 'arm64') else min(8, os.cpu_count() or 2)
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
