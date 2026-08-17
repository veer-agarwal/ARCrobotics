#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage: ./scripts/plan-path.sh X Y [YAW_DEGREES]

Request a path from the current Odin-localized pose to a goal in the map frame.
Planning mode must already be running. This command cannot move the robot.
EOF
}

if [[ $# -lt 2 || $# -gt 3 ]]; then
    usage
    exit 2
fi

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
container_name="ultraviolet-odin1-planning"
docker_command=(docker)
yaw_degrees="${3:-0}"

if ! command -v docker >/dev/null 2>&1; then
    echo "Docker is not installed or is not available on PATH."
    exit 1
fi
if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi
if [[ "$("${docker_command[@]}" inspect --format '{{.State.Running}}' \
    "${container_name}" 2>/dev/null || true)" != "true" ]]; then
    echo "Planning mode is not running."
    echo "Start it with: ./scripts/run.sh planning runtime/maps/MAP_NAME/deployment.yaml --visualize"
    exit 1
fi

cd "${repo_root}"
"${docker_command[@]}" exec "${container_name}" bash -lc \
    'source /opt/ros/humble/setup.bash
    source /workspace/ros_ws/install/setup.bash
    exec ros2 run ultraviolet_odin1_nav request_path.py "$@"' \
    bash "$1" "$2" "${yaw_degrees}"
