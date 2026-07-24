#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
host_uid="$(id -u)"
host_gid="$(id -g)"

docker_command=(docker)
if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi

echo "Building the ROS image for host UID:GID ${host_uid}:${host_gid}"

cd "${repo_root}"
"${docker_command[@]}" compose build \
    --build-arg "USER_UID=${host_uid}" \
    --build-arg "USER_GID=${host_gid}" \
    ros
