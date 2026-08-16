#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
launcher_source="${repo_root}/config/xrdp/startwm-jetson-team.sh"
launcher_target="/etc/xrdp/startwm-jetson-team.sh"
xrdp_config="/etc/xrdp/xrdp.ini"
sesman_config="/etc/xrdp/sesman.ini"

usage() {
    cat <<'EOF'
Usage: ./scripts/setup-remote-desktop.sh

Installs a separate XFCE desktop for XRDP, restricts RDP to Jetson localhost,
and enables access through an SSH tunnel. Run this once on each Jetson host.

The script does not change NVIDIA desktop files, user passwords, SSH settings,
or a user's ~/.xsessionrc. It is safe to run again.
EOF
}

case "${1:-}" in
    "") ;;
    -h|--help)
        usage
        exit 0
        ;;
    *)
        usage
        exit 2
        ;;
esac

if [[ ! -r /etc/os-release ]]; then
    echo "Cannot identify the host operating system."
    exit 1
fi

# shellcheck disable=SC1091
source /etc/os-release
if [[ "${ID:-}" != "ubuntu" ]]; then
    echo "This installer supports Ubuntu Jetson hosts only."
    exit 1
fi

if [[ "$(uname -m)" != "aarch64" ]]; then
    echo "This installer supports ARM64 Jetson hosts only."
    exit 1
fi

if [[ ! -r "${launcher_source}" ]]; then
    echo "Missing XRDP launcher: ${launcher_source}"
    exit 1
fi

echo "[1/6] Checking administrator access"
sudo -v

echo "[2/6] Installing XRDP and its separate XFCE desktop"
sudo apt-get update
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
    dbus-x11 \
    thunar \
    xfce4-panel \
    xfce4-session \
    xfce4-terminal \
    xfdesktop4 \
    xfwm4 \
    xorgxrdp \
    xrdp

echo "[3/6] Installing the XRDP-only desktop launcher"
sudo install --owner=root --group=root --mode=0755 \
    "${launcher_source}" "${launcher_target}"

echo "[4/6] Restricting XRDP to the SSH tunnel"
sudo sed -i \
    '0,/^port=.*$/s#^port=.*$#port=tcp://127.0.0.1:3389#' \
    "${xrdp_config}"
sudo sed -i \
    's#^EnableUserWindowManager=.*#EnableUserWindowManager=false#' \
    "${sesman_config}"
sudo sed -i \
    's#^DefaultWindowManager=.*#DefaultWindowManager=startwm-jetson-team.sh#' \
    "${sesman_config}"
sudo usermod --append --groups ssl-cert xrdp

echo "[5/6] Enabling the remote desktop services"
sudo systemctl enable xrdp xrdp-sesman
sudo systemctl restart xrdp-sesman xrdp

echo "[6/6] Verifying the installation"
if [[ "$(systemctl is-active xrdp)" != "active" ]] \
    || [[ "$(systemctl is-active xrdp-sesman)" != "active" ]]; then
    echo "XRDP services did not start."
    exit 1
fi

if ! grep -qx 'port=tcp://127.0.0.1:3389' "${xrdp_config}"; then
    echo "XRDP is not restricted to Jetson localhost."
    exit 1
fi

if ! grep -qx 'EnableUserWindowManager=false' "${sesman_config}" \
    || ! grep -qx \
        'DefaultWindowManager=startwm-jetson-team.sh' "${sesman_config}"; then
    echo "XRDP is not using the project desktop launcher."
    exit 1
fi

listener_ready=0
for _ in {1..15}; do
    if ss -lnt \
        | awk '$4 == "127.0.0.1:3389" { found = 1 } END { exit !found }'; then
        listener_ready=1
        break
    fi
    sleep 1
done

if (( ! listener_ready )); then
    echo "XRDP is not listening on 127.0.0.1:3389."
    exit 1
fi

echo
echo "Remote desktop setup is complete."
echo "On a client computer, keep this command running:"
echo "  ssh -L 13389:127.0.0.1:3389 ACCOUNT@JETSON_IP"
echo "Then connect Windows App to:"
echo "  127.0.0.1:13389"
echo "Use the Jetson account name and password at the XRDP login screen."

sshd_settings="$(sudo sshd -T 2>/dev/null)"
if grep -x 'passwordauthentication yes' <<<"${sshd_settings}" >/dev/null; then
    echo "SSH password authentication is enabled."
else
    echo "SSH password authentication is not enabled; use an authorized SSH key."
fi
