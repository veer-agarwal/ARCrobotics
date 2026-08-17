#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage:
  ./scripts/set-mission-goal.sh PROFILE GOAL [X_M Y_M YAW_DEG]
  ./scripts/set-mission-goal.sh PROFILE --list
  ./scripts/set-mission-goal.sh PROFILE --validate

GOAL is red_home, blue_home, or objective. Omit coordinates to capture one
map-frame pose from RViz. Planning mode must use the same sealed profile.
EOF
}

if [[ $# -ge 1 ]]; then
    case "$1" in
        -h|--help)
            usage
            exit 0
            ;;
    esac
fi
if [[ $# -lt 2 ]]; then
    usage
    exit 2
fi

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
profile_argument="$1"
operation="$2"
docker_command=(docker)

if [[ "${profile_argument}" = /* ]]; then
    profile_candidate="${profile_argument}"
else
    profile_candidate="${repo_root}/${profile_argument}"
fi
if [[ ! -f "${profile_candidate}" || ! -s "${profile_candidate}" ]]; then
    echo "Deployment profile is missing or empty: ${profile_candidate}"
    exit 1
fi
profile_host="$(realpath -- "${profile_candidate}")"
case "${profile_host}" in
    "${repo_root}/"*) ;;
    *)
        echo "The deployment profile must be inside this repository:"
        echo "${profile_host}"
        exit 1
        ;;
esac
profile_relative="${profile_host#"${repo_root}/"}"
profile_container="/workspace/${profile_relative}"

if ! command -v docker >/dev/null 2>&1; then
    echo "Docker is not installed or is not available on PATH."
    exit 1
fi
if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi
if ! "${docker_command[@]}" info >/dev/null 2>&1; then
    echo "The Docker daemon is not accessible."
    exit 1
fi

capture_install="${repo_root}/ros_ws/install/ultraviolet_odin1_nav/lib/ultraviolet_odin1_nav/capture_deployment_goal.py"
if [[ ! -x "${capture_install}" && ! -L "${capture_install}" ]]; then
    echo "The mission-goal tools have not been built."
    echo "Run ./scripts/build.sh first."
    exit 1
fi

run_nav_tool() {
    local executable="$1"
    shift
    cd "${repo_root}"
    "${docker_command[@]}" compose run --rm -T ros bash -lc \
        'source /opt/ros/humble/setup.bash
        source /workspace/ros_ws/install/setup.bash
        exec ros2 run ultraviolet_odin1_nav "$@"' \
        bash "${executable}" "$@"
}

case "${operation}" in
    --list)
        if [[ $# -ne 2 ]]; then
            usage
            exit 2
        fi
        run_nav_tool deployment_profile.py list-goals \
            "${profile_container}" --format yaml
        ;;
    --validate)
        if [[ $# -ne 2 ]]; then
            usage
            exit 2
        fi
        run_nav_tool deployment_profile.py validate-mission \
            "${profile_container}"
        ;;
    red_home|blue_home|objective)
        if [[ $# -ne 2 && $# -ne 5 ]]; then
            usage
            exit 2
        fi
        if [[ $# -eq 5 ]]; then
            run_nav_tool deployment_profile.py set-goal \
                "${profile_container}" "${operation}" \
                --x-m "$3" --y-m "$4" --yaw-deg "$5"
            exit 0
        fi

        active_container=""
        for candidate in \
            ultraviolet-odin1-planning \
            ultraviolet-odin1-navigation \
            ultraviolet-odin1-localization; do
            if [[ "$("${docker_command[@]}" inspect --format \
                '{{.State.Running}}' "${candidate}" 2>/dev/null || true)" == "true" ]]; then
                active_container="${candidate}"
                break
            fi
        done
        if [[ -z "${active_container}" ]]; then
            echo "No RViz-capable Odin mode is running."
            echo "Start: ./scripts/run.sh planning ${profile_relative} --visualize"
            exit 1
        fi
        active_profile="$("${docker_command[@]}" inspect --format \
            '{{range .Config.Env}}{{println .}}{{end}}' "${active_container}" \
            | sed -n 's/^ODIN_DEPLOYMENT_PROFILE=//p')"
        if [[ "${active_profile}" != "${profile_container}" ]]; then
            echo "The active RViz mode does not use this deployment profile."
            echo "Active: ${active_profile:-unknown}"
            echo "Target: ${profile_container}"
            exit 1
        fi

        echo "Waiting to capture '${operation}' from ${active_container}."
        echo "In RViz, select 2D Goal Pose. Click and drag on a free map cell."
        echo "Press Ctrl+C here to cancel without changing the profile."
        run_nav_tool capture_deployment_goal.py \
            "${profile_container}" "${operation}"
        ;;
    *)
        echo "Unknown goal or option: ${operation}"
        usage
        exit 2
        ;;
esac
