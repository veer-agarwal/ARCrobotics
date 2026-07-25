#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
docker_command=(docker)

if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi

mkdir -p "${repo_root}/runtime/maps"

cd "${repo_root}"
"${docker_command[@]}" compose run --rm ros bash -lc \
    "source /opt/ros/humble/setup.bash \
    && source /workspace/ros_ws/install/setup.bash \
    && ros2 launch ultraviolet_odin1_nav odin1_bringup.launch.py \
        config_file:=/workspace/ros_ws/src/ultraviolet_odin1_nav/config/odin1_mapping.yaml"
