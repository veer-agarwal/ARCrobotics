#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
docker_command=(docker)

if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi

cd "${repo_root}"
"${docker_command[@]}" compose run --rm ros bash -lc \
    "cd /workspace/ros_ws && vcs import src < dependencies.repos"
