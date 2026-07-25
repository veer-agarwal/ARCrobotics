#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
docker_command=(docker)

if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi

cd "${repo_root}"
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
