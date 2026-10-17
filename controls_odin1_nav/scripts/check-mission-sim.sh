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
    | grep -Fxq ultraviolet-mission-sim; then
    echo "The robotless mission test is not running."
    echo "Start it first: ./scripts/run-mission-sim.sh idle"
    exit 1
fi

cd "${repo_root}"
"${docker_command[@]}" exec ultraviolet-mission-sim bash -lc '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    source /workspace/ros_ws/install/setup.bash
    set -u

    test "$(ros2 topic type /mission/state)" = "std_msgs/msg/String"
    timeout 5 ros2 topic echo --once /mission/state \
        --qos-durability transient_local --qos-reliability reliable
    ros2 run ultraviolet_referee_sim check_fake_referee_graph
    ros2 run ultraviolet_mission_manager check_mission_graph
    echo "Mission test passed: referee input and decision-only graph are valid."
'
