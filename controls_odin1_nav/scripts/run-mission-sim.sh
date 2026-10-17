#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage: ./scripts/run-mission-sim.sh idle|running|low_hp

Starts fake referee state and the decision-only mission manager. It does not
start Nav2, open a serial port, or expose a motion command.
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

echo "Starting decision-only mission test: ${scenario}"
echo "Stop it with Ctrl+C."
cd "${repo_root}"
"${docker_command[@]}" compose run --rm \
    --name ultraviolet-mission-sim \
    ros bash -lc \
    "source /opt/ros/humble/setup.bash \
    && source /workspace/ros_ws/install/setup.bash \
    && ros2 launch ultraviolet_mission_manager robotless_mission.launch.py \
        scenario:=${scenario}"
