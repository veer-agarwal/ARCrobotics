#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
unit_template="${repo_root}/config/systemd/odin1-nav.service.in"
environment_source="${repo_root}/config/systemd/launcher.env"
unit_target="/etc/systemd/system/odin1-nav.service"
environment_dir="/etc/odin1-nav"
environment_target="${environment_dir}/launcher.env"
service_user="$(id -un)"
service_group="$(id -gn)"
service_home="${HOME}"
rendered_unit=""

usage() {
    cat <<'EOF'
Usage: ./scripts/setup-systemd-launcher.sh

Install the fail-closed Odin1 systemd launcher for the current Jetson account.
The installer does not configure a mode, start the service, or enable it at
boot. Run this script without sudo; it requests administrator access itself.
EOF
}

cleanup() {
    if [[ -n "${rendered_unit}" && -e "${rendered_unit}" ]]; then
        rm -- "${rendered_unit}"
    fi
}
trap cleanup EXIT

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
if [[ $# -gt 1 ]]; then
    usage
    exit 2
fi

if [[ "${EUID}" -eq 0 ]]; then
    echo "Run this installer as the Jetson account, not with sudo."
    exit 1
fi
if [[ "$(uname -m)" != "aarch64" ]]; then
    echo "This installer supports ARM64 Jetson hosts only."
    exit 1
fi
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
if [[ ! -r "${unit_template}" || ! -r "${environment_source}" ]]; then
    echo "The systemd launcher templates are missing."
    exit 1
fi
if ! command -v systemctl >/dev/null 2>&1 \
    || ! command -v systemd-analyze >/dev/null 2>&1; then
    echo "systemd tools are unavailable on this host."
    exit 1
fi
if ! getent group docker >/dev/null; then
    echo "The Docker group is missing. Install Docker before this launcher."
    exit 1
fi
if ! getent group dialout >/dev/null; then
    echo "The dialout group is missing. Serial MCU access cannot be configured."
    exit 1
fi
for value in \
    "${repo_root}" "${service_user}" "${service_group}" "${service_home}"; do
    if [[ ! "${value}" =~ ^[A-Za-z0-9._/-]+$ ]]; then
        echo "The systemd launcher does not support this account or path: ${value}"
        exit 1
    fi
done
if systemctl is-active --quiet odin1-nav.service; then
    echo "Stop odin1-nav.service before reinstalling its unit."
    exit 1
fi

rendered_unit="$(mktemp --suffix=.service)"
sed \
    -e "s|__ODIN_NAV_REPO__|${repo_root}|g" \
    -e "s|__ODIN_NAV_USER__|${service_user}|g" \
    -e "s|__ODIN_NAV_GROUP__|${service_group}|g" \
    -e "s|__ODIN_NAV_HOME__|${service_home}|g" \
    "${unit_template}" >"${rendered_unit}"
systemd-analyze verify "${rendered_unit}"

echo "[1/4] Checking administrator access"
sudo -v

echo "[2/4] Installing the service unit"
sudo install --owner=root --group=root --mode=0644 \
    "${rendered_unit}" "${unit_target}"

echo "[3/4] Installing the fail-closed configuration"
sudo install --directory --owner=root --group=root --mode=0755 \
    "${environment_dir}"
if ! sudo test -e "${environment_target}"; then
    sudo install --owner=root --group=root --mode=0644 \
        "${environment_source}" "${environment_target}"
else
    echo "Keeping the existing ${environment_target}."
fi

echo "[4/4] Reloading and verifying systemd"
sudo systemctl daemon-reload
sudo systemd-analyze verify "${unit_target}"
sudo systemctl reset-failed odin1-nav.service >/dev/null 2>&1 || true

echo
echo "The Odin1 systemd launcher is installed and inactive."
echo "Configure it with:"
echo "  ./scripts/odin-service.sh configure mapping PROFILE --foxglove"
echo "Then start it with:"
echo "  ./scripts/odin-service.sh start"
echo "The installer did not enable automatic boot startup."
