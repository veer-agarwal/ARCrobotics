#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage: ./scripts/run.sh <mode>

Modes:
  rviz       Map with a local RViz window on the Jetson (recommended)
  foxglove   Map and stream visualization to TCP port 8765
  mapping    Map without starting a visualization client
  odometry   Run the minimal odometry-only hardware diagnostic
EOF
}

if [[ $# -ne 1 ]]; then
    usage
    exit 2
fi

mode="$1"
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
docker_command=(docker)

if ! command -v docker >/dev/null 2>&1; then
    echo "Docker is not installed or is not available on PATH."
    exit 1
fi

if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi

if [[ ! -f "${repo_root}/ros_ws/install/setup.bash" ]]; then
    echo "The ROS workspace has not been built. Run ./scripts/setup.sh first."
    exit 1
fi

compose_arguments=(compose run --rm)
launch_command=""
display_access_added=0
host_user="$(id -un)"

cleanup_display_access() {
    if [[ "${display_access_added}" -eq 1 ]]; then
        xhost -SI:localuser:"${host_user}" >/dev/null 2>&1 || true
    fi
}
trap cleanup_display_access EXIT

case "${mode}" in
    rviz)
        if [[ -z "${DISPLAY:-}" ]]; then
            echo "No graphical DISPLAY is available. Run this from the Jetson desktop."
            exit 1
        fi
        if ! command -v xhost >/dev/null 2>&1; then
            echo "The host xhost command is required for local RViz."
            exit 1
        fi

        display_number="${DISPLAY#*:}"
        display_number="${display_number%%.*}"
        if [[ ! -S "/tmp/.X11-unix/X${display_number}" ]]; then
            echo "The X11 socket for DISPLAY=${DISPLAY} was not found."
            exit 1
        fi

        xhost +SI:localuser:"${host_user}" >/dev/null
        display_access_added=1
        compose_arguments+=(
            --env "DISPLAY=${DISPLAY}"
            --env "QT_X11_NO_MITSHM=1"
            --env "NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display"
            --volume "/tmp/.X11-unix:/tmp/.X11-unix:rw"
        )
        launch_command="ros2 launch ultraviolet_odin1_nav odin1_rviz.launch.py"
        ;;
    foxglove)
        compose_arguments+=(--service-ports)
        launch_command="ros2 launch ultraviolet_odin1_nav odin1_foxglove.launch.py"
        ;;
    mapping)
        launch_command="ros2 launch ultraviolet_odin1_nav odin1_bringup.launch.py config_file:=/workspace/ros_ws/src/ultraviolet_odin1_nav/config/odin1_mapping.yaml"
        ;;
    odometry)
        launch_command="ros2 launch ultraviolet_odin1_nav odin1_bringup.launch.py"
        ;;
    *)
        echo "Unknown mode: ${mode}"
        usage
        exit 2
        ;;
esac

if [[ "${mode}" != "odometry" ]]; then
    mkdir -p "${repo_root}/runtime/maps"
fi

cd "${repo_root}"
"${docker_command[@]}" "${compose_arguments[@]}" ros bash -lc \
    "source /opt/ros/humble/setup.bash \
    && source /workspace/ros_ws/install/setup.bash \
    && ${launch_command}"
