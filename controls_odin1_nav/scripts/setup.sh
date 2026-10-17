#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
docker_command=(docker)

if ! command -v docker >/dev/null 2>&1; then
    echo "Docker is not installed or is not available on PATH."
    exit 1
fi

if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi

host_uid="$(id -u)"
host_gid="$(id -g)"
source_rule="${repo_root}/docker/99-odin-usb.rules"
installed_rule="/etc/udev/rules.d/99-odin-usb.rules"

echo "[1/4] Installing the Odin1 USB permission rule"
sudo install --owner=root --group=root --mode=0644 \
    "${source_rule}" "${installed_rule}"
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb

echo "[2/4] Building the ROS image for host UID:GID ${host_uid}:${host_gid}"
cd "${repo_root}"
"${docker_command[@]}" compose build \
    --build-arg "USER_UID=${host_uid}" \
    --build-arg "USER_GID=${host_gid}" \
    ros

echo "[3/4] Importing the pinned Odin driver and applying its compatibility patch"
"${docker_command[@]}" compose run --rm ros bash -lc \
    "cd /workspace/ros_ws \
    && vcs import src < dependencies.repos \
    && if git -C src/odin_ros_driver apply --unidiff-zero --reverse --check \
        ../../patches/odin_ros_driver/0001-honor-ros2-config-file.patch 2>/dev/null; then \
        echo 'Odin driver patch already applied'; \
    else \
        git -C src/odin_ros_driver apply --unidiff-zero --check \
            ../../patches/odin_ros_driver/0001-honor-ros2-config-file.patch \
        && git -C src/odin_ros_driver apply --unidiff-zero \
            ../../patches/odin_ros_driver/0001-honor-ros2-config-file.patch; \
    fi"

echo "[4/4] Building the ROS workspace"
"${repo_root}/scripts/build.sh"

echo
echo "Setup complete. Reconnect the Odin1 if it was attached during setup."
echo "Then check the system with: ./scripts/preflight.sh"
echo "Start local mapping with:    ./scripts/run.sh mapping config/deployments/current_test_setup.yaml --visualize"
