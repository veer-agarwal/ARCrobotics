#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage: ./scripts/run-referee-sim.sh idle|running|low_hp

Publishes fake referee state inside the ROS container. It does not open a
serial port, start Nav2, publish RobotControl, or publish a velocity command.
EOF
}

if [[ $# -ne 1 ]]; then
    usage
    exit 2
fi

scenario="$1"
case "${scenario}" in
    idle|running|low_hp) ;;
    *)
        echo "Unknown referee scenario: ${scenario}"
        usage
        exit 2
        ;;
esac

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
    echo "The ROS workspace has not been built. Run ./scripts/build.sh first."
    exit 1
fi

echo "Starting explicit fake referee scenario: ${scenario}"
echo "Stop it with Ctrl+C."
cd "${repo_root}"
"${docker_command[@]}" compose run --rm \
    --name ultraviolet-referee-sim \
    ros bash -lc \
    "source /opt/ros/humble/setup.bash \
    && source /workspace/ros_ws/install/setup.bash \
    && ros2 launch ultraviolet_referee_sim fake_referee.launch.py scenario:=${scenario}"
