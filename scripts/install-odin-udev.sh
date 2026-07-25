#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source_rule="${repo_root}/docker/99-odin-usb.rules"
installed_rule="/etc/udev/rules.d/99-odin-usb.rules"

sudo install --owner=root --group=root --mode=0644 \
    "${source_rule}" "${installed_rule}"
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb

echo "Installed ${installed_rule}"
echo "Reconnect the Odin1 if its existing device-node permissions did not change."
