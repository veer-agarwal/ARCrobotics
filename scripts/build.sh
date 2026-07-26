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
    && export CMAKE_BUILD_PARALLEL_LEVEL=1 \
    && colcon build \
        --executor sequential \
        --parallel-workers 1 \
        --symlink-install \
        --cmake-args -DBUILD_SYSTEM=ROS2"
