#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
docker_command=(docker)

if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi

if [[ -z "${DISPLAY:-}" ]]; then
    echo "No graphical DISPLAY is available. Run this from the Jetson desktop."
    exit 1
fi

if ! command -v xhost >/dev/null 2>&1; then
    echo "The host xhost command is required to grant temporary display access."
    exit 1
fi

display_number="${DISPLAY#*:}"
display_number="${display_number%%.*}"
if [[ ! -S "/tmp/.X11-unix/X${display_number}" ]]; then
    echo "The X11 socket for DISPLAY=${DISPLAY} was not found."
    exit 1
fi

host_user="$(id -un)"
display_access_added=0

cleanup_display_access() {
    if [[ "${display_access_added}" -eq 1 ]]; then
        xhost -SI:localuser:"${host_user}" >/dev/null 2>&1 || true
    fi
}
trap cleanup_display_access EXIT

xhost +SI:localuser:"${host_user}" >/dev/null
display_access_added=1

mkdir -p "${repo_root}/runtime/maps"

cd "${repo_root}"
"${docker_command[@]}" compose run --rm \
    --env "DISPLAY=${DISPLAY}" \
    --env "QT_X11_NO_MITSHM=1" \
    --env "NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display" \
    --volume "/tmp/.X11-unix:/tmp/.X11-unix:rw" \
    ros bash -lc \
    "source /opt/ros/humble/setup.bash \
    && source /workspace/ros_ws/install/setup.bash \
    && ros2 launch ultraviolet_odin1_nav odin1_rviz.launch.py"
