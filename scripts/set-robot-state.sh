#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage: ./scripts/set-robot-state.sh red|blue CURRENT_HP SHOOTER_HEAT [ROBOT_ID]

Changes the running fake referee robot state. The alliance selects red_home
or blue_home when the decision-only mission policy requests recovery.
This test command cannot command Nav2, the chassis, the turret, or a motor.
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    usage
    exit 0
fi

if [[ $# -lt 3 || $# -gt 4 ]]; then
    usage
    exit 2
fi

alliance="$1"
current_hp="$2"
shooter_heat="$3"
robot_id="${4:-0}"
case "${alliance}" in
    red) team_color=false ;;
    blue) team_color=true ;;
    *)
        echo "ALLIANCE must be red or blue."
        exit 2
        ;;
esac
for value_name in current_hp shooter_heat; do
    value="${!value_name}"
    if [[ ! "${value}" =~ ^[0-9]{1,5}$ ]] \
        || (( 10#${value} > 65535 )); then
        echo "${value_name^^} must be an integer from 0 through 65535."
        exit 2
    fi
done
if [[ ! "${robot_id}" =~ ^[0-9]{1,3}$ ]] \
    || (( 10#${robot_id} > 255 )); then
    echo "ROBOT_ID must be an integer from 0 through 255."
    exit 2
fi

current_hp=$((10#${current_hp}))
shooter_heat=$((10#${shooter_heat}))
robot_id=$((10#${robot_id}))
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
    && ros2 topic pub --once /referee_sim/set_robot_status \
        rm_decision_interfaces/msg/RobotStatus \
        '{robot_id: ${robot_id}, current_hp: ${current_hp}, shooter_heat: ${shooter_heat}, team_color: ${team_color}, is_attacked: false}'"

echo "Fake robot status set: alliance=${alliance}, hp=${current_hp}, heat=${shooter_heat}, id=${robot_id}"
