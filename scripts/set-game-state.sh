#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage: ./scripts/set-game-state.sh GAME_PROGRESS STAGE_REMAIN_TIME

Changes the running fake referee game status. This test command cannot command
Nav2, the chassis, the turret, or a motor.
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    usage
    exit 0
fi

if [[ $# -ne 2 ]]; then
    usage
    exit 2
fi

game_progress="$1"
stage_remain_time="$2"
if [[ ! "${game_progress}" =~ ^[0-9]{1,3}$ ]] \
    || (( 10#${game_progress} > 255 )); then
    echo "GAME_PROGRESS must be an integer from 0 through 255."
    exit 2
fi
if [[ ! "${stage_remain_time}" =~ ^[0-9]{1,5}$ ]] \
    || (( 10#${stage_remain_time} > 65535 )); then
    echo "STAGE_REMAIN_TIME must be an integer from 0 through 65535."
    exit 2
fi

game_progress=$((10#${game_progress}))
stage_remain_time=$((10#${stage_remain_time}))
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
docker_command=(docker)

if ! command -v docker >/dev/null 2>&1; then
    echo "Docker is not installed or is not available on PATH."
    exit 1
fi
if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi
container_name=""
for candidate in ultraviolet-referee-sim ultraviolet-mission-sim; do
    if "${docker_command[@]}" ps --format '{{.Names}}' \
        | grep -Fxq "${candidate}"; then
        container_name="${candidate}"
        break
    fi
done
if [[ -z "${container_name}" ]]; then
    echo "The fake referee is not running."
    echo "Start it with ./scripts/run-referee-sim.sh or run-mission-sim.sh."
    exit 1
fi

cd "${repo_root}"
"${docker_command[@]}" exec "${container_name}" bash -lc \
    "source /opt/ros/humble/setup.bash \
    && source /workspace/ros_ws/install/setup.bash \
    && ros2 topic pub --once /referee_sim/set_game_status \
        rm_decision_interfaces/msg/GameStatus \
        '{game_progress: ${game_progress}, stage_remain_time: ${stage_remain_time}}'"

echo "Fake game status set: progress=${game_progress}, remaining=${stage_remain_time} s"
