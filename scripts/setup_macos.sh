#!/usr/bin/env bash
# One-time setup for running ArcSim on a Mac (Apple silicon; Intel works the
# same way but is not the target). Safe to run again: it only checks the host
# and creates the repository's .venv. It never installs system software or
# changes Docker Desktop settings; it tells you what to change instead.
#
#   bash scripts/setup_macos.sh
#   ./arc bootstrap      # then, as on Linux
#   ./arc
#
# See docs/MACOS.md.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
problems=0
ok()   { printf '  ok    %s\n' "$*"; }
warn() { printf '  WARN  %s\n' "$*"; }
fail() { printf '  FAIL  %s\n' "$*"; problems=$((problems + 1)); }

if [[ "$(uname -s)" != "Darwin" ]]; then
    echo "This script is for macOS. On Linux follow QUICKSTART.md." >&2
    exit 1
fi

echo "Host"
arch="$(uname -m)"
if [[ "${arch}" == "arm64" ]]; then
    ok "Apple silicon (arm64): the image builds natively for arm64"
else
    warn "${arch}: Intel Macs build the amd64 image; untested"
fi

echo "Python"
if [[ ! -x "${REPO}/.venv/bin/python3" ]]; then
    python3 -m venv "${REPO}/.venv"
fi
"${REPO}/.venv/bin/python3" -m pip install --quiet --disable-pip-version-check pyyaml
ok ".venv with PyYAML (./arc uses it automatically)"

echo "Git access"
if ssh -o BatchMode=yes -o ConnectTimeout=10 -T git@gitlab.com 2>&1 | grep -q 'Welcome to GitLab'; then
    ok "SSH key accepted by gitlab.com"
else
    fail "ssh -T git@gitlab.com did not greet you: add an SSH key to your GitLab account"
fi

echo "Docker (Docker Desktop or Rancher Desktop with the dockerd/moby engine)"
if ! command -v docker >/dev/null; then
    fail "docker not found: install Docker Desktop or Rancher Desktop (Apple silicon build)"
elif ! docker info >/dev/null 2>&1; then
    fail "the Docker engine is not running: start Docker Desktop or Rancher Desktop"
else
    engine="$(docker info --format '{{.Name}}' 2>/dev/null || true)"
    ok "Docker engine is running (${engine})"
    if [[ "${engine}" == *rancher* ]]; then
        settings="Rancher Desktop > Preferences > Virtual Machine"
    else
        settings="Docker Desktop > Settings > Resources"
    fi
    if ! docker compose version >/dev/null 2>&1; then
        fail "docker compose v2 is missing: update Docker Desktop / Rancher Desktop"
    fi
    mem_bytes="$(docker info --format '{{.MemTotal}}' 2>/dev/null || echo 0)"
    mem_gb=$((mem_bytes / 1024 / 1024 / 1024))
    cpus="$(docker info --format '{{.NCPU}}' 2>/dev/null || echo 0)"
    if (( mem_gb < 4 )); then
        fail "The Docker VM has ${mem_gb} GB of memory; give it at least 4 GB, 8 GB recommended (${settings})"
    elif (( mem_gb < 8 )); then
        warn "The Docker VM has ${mem_gb} GB of memory; 8 GB recommended for Gazebo + Nav2 (${settings})"
        echo "        Below 8 GB ./arc builds with one compiler job, so the first build is slower."
    else
        ok "Docker VM: ${mem_gb} GB memory, ${cpus} CPUs"
    fi
    if (( cpus < 4 )); then
        warn "only ${cpus} CPUs for Docker: the CPU-rendered sensors will run slowly (${settings})"
    fi
    server_arch="$(docker info --format '{{.Architecture}}' 2>/dev/null || true)"
    if [[ "${arch}" == "arm64" && "${server_arch}" != "aarch64" ]]; then
        warn "Docker reports ${server_arch:-unknown} instead of aarch64: check that it is the Apple silicon build"
    fi
    # colcon's --symlink-install writes symlinks into the shared workspace/ and
    # reads them back. Some VM file-sharing modes (Rancher Desktop's
    # reverse-sshfs) create them but cannot read them.
    probe="$(mktemp -d "${REPO}/.share-probe.XXXXXX")"
    if docker run --rm -v "${probe}:/p" busybox sh -c \
            'ln -s /p/target /p/link && test "$(readlink /p/link)" = /p/target' >/dev/null 2>&1; then
        ok "the repository is shared into the VM, symlinks work"
    else
        fail "symlinks in the shared repository cannot be read from a container. Rancher Desktop:"
        echo "        Preferences > Virtual Machine > Volumes: 9p (QEMU) or virtiofs (VZ), not reverse-sshfs"
    fi
    rm -rf "${probe}"
fi

echo "Windows (optional: Gazebo and RViz; the dashboard needs none)"
if [[ -x /opt/X11/bin/xhost ]] || command -v xhost >/dev/null; then
    ok "XQuartz is installed. In XQuartz > Settings > Security, tick"
    echo "        'Allow connections from network clients', then log out and back in."
else
    warn "XQuartz not installed: Open Gazebo / Open RViz will not work."
    echo "        Optional: brew install --cask xquartz (see docs/MACOS.md)"
fi

echo
if (( problems )); then
    echo "${problems} problem(s) above. Fix them and run this script again."
    exit 1
fi
cat <<'EOF'
Ready. Next:
  ./arc bootstrap    first time: fetches deps and builds the image (ros_gz is
                     compiled from source on arm64, so this takes a while)
  ./arc              opens the dashboard; Headless / Testing mode works best on a Mac
EOF
