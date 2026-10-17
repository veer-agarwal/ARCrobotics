#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
docker_command=(docker)

if ! command -v docker >/dev/null 2>&1; then
    echo "Docker is not installed or is not available on PATH."
    exit 1
fi
if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi
if ! "${docker_command[@]}" ps --format '{{.Names}}' \
    | grep -Fxq ultraviolet-referee-sim; then
    echo "The fake referee is not running."
    echo "Start it first: ./scripts/run-referee-sim.sh idle"
    exit 1
fi

cd "${repo_root}"
"${docker_command[@]}" exec ultraviolet-referee-sim bash -lc '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    source /workspace/ros_ws/install/setup.bash
    set -u

    test "$(ros2 topic type /game_status)" = \
        "rm_decision_interfaces/msg/GameStatus"
    test "$(ros2 topic type /robot_status)" = \
        "rm_decision_interfaces/msg/RobotStatus"
    test "$(ros2 topic type /all_robot_hp)" = \
        "rm_decision_interfaces/msg/AllRobotHP"

    timeout 5 ros2 topic echo --once /game_status \
        --qos-durability volatile --qos-reliability reliable
    timeout 5 ros2 topic echo --once /robot_status \
        --qos-durability volatile --qos-reliability reliable
    timeout 5 ros2 topic echo --once /all_robot_hp \
        --qos-durability volatile --qos-reliability reliable

    ros2 run ultraviolet_referee_sim check_fake_referee_graph
    echo "Fake referee check passed: three state topics, exact state-only graph."
'
