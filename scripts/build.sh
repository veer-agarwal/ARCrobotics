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

cd "${repo_root}"
"${docker_command[@]}" compose run --rm ros bash -lc \
    "cd /workspace/ros_ws \
    && source /opt/ros/humble/setup.bash \
    && if [[ -d build/ultraviolet_odin1_nav ]]; then \
        rm -r -- build/ultraviolet_odin1_nav; \
    fi \
    && if [[ -d install/ultraviolet_odin1_nav ]]; then \
        rm -r -- install/ultraviolet_odin1_nav; \
    fi \
    && export CMAKE_BUILD_PARALLEL_LEVEL=1 \
    && colcon build \
        --packages-select odin_ros_driver \
        --executor sequential \
        --parallel-workers 1 \
        --symlink-install \
        --cmake-args -DBUILD_SYSTEM=ROS2 \
    && source install/setup.bash \
    && colcon build \
        --packages-select ultraviolet_odin1_nav \
        --executor sequential \
        --parallel-workers 1 \
        --symlink-install"
