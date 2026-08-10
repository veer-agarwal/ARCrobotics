#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage:
  ./scripts/run.sh mapping MAP_NAME [--visualize]
  ./scripts/run.sh localization MAP_NAME [--visualize]
  ./scripts/run.sh planning MAP_NAME [--visualize]
  ./scripts/run.sh navigation MAP_NAME [--visualize]
  ./scripts/run.sh view-map MAP_NAME
  ./scripts/run.sh odometry

Modes:
  mapping       Start Odin mapping and record the paired source cloud
  localization Load the paired Odin and Nav2 maps for saved-map localization
  planning      Localize and start the path planner without motion control
  navigation    Start the standard Nav2 replanning and control loop
  view-map      Show a saved source_cloud.pcd in local RViz without the Odin1
  odometry      Run the minimal odometry-only hardware diagnostic

MAP_NAME must start with a lowercase letter or number. It can contain only
lowercase letters, numbers, hyphens, and underscores.
EOF
}

validate_map_name() {
    if [[ ! "$1" =~ ^[a-z0-9][a-z0-9_-]{0,63}$ ]]; then
        echo "Invalid map name: $1"
        echo "Use 1 to 64 lowercase letters, numbers, hyphens, or underscores."
        exit 2
    fi
}

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
docker_command=(docker)
compose_arguments=(compose run --rm)
launch_command=""
display_access_added=0
mapping_marker=""
mapping_dir=""
host_user="$(id -un)"

cleanup() {
    if [[ "${display_access_added}" -eq 1 ]]; then
        xhost -SI:localuser:"${host_user}" >/dev/null 2>&1 || true
    fi

    # Remove only an empty session reservation made by this invocation.
    if [[ -n "${mapping_marker}" && -f "${mapping_marker}" ]]; then
        entry_count="$(find "${mapping_dir}" -mindepth 1 -maxdepth 1 | wc -l)"
        if [[ "${entry_count}" -eq 1 ]]; then
            rm -- "${mapping_marker}"
            rmdir -- "${mapping_dir}" 2>/dev/null || true
        fi
    fi
}
trap cleanup EXIT

enable_local_display() {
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
}

if [[ $# -lt 1 ]]; then
    usage
    exit 2
fi

case "$1" in
    -h|--help)
        usage
        exit 0
        ;;
esac

mode="$1"
shift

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

if [[ ! -f "${repo_root}/ros_ws/install/setup.bash" ]]; then
    echo "The ROS workspace has not been built. Run ./scripts/setup.sh first."
    exit 1
fi

case "${mode}" in
    mapping)
        if [[ $# -lt 1 || $# -gt 2 ]]; then
            usage
            exit 2
        fi
        map_name="$1"
        option="${2:-}"
        validate_map_name "${map_name}"
        if [[ -n "${option}" && "${option}" != "--visualize" ]]; then
            echo "Unknown mapping option: ${option}"
            usage
            exit 2
        fi

        maps_root="${repo_root}/runtime/maps"
        mapping_dir="${maps_root}/${map_name}"
        mapping_marker="${mapping_dir}/.recording"
        if [[ -e "${mapping_dir}" ]]; then
            echo "Map destination already exists: ${mapping_dir}"
            echo "Choose another map name. Mapping does not overwrite data."
            exit 1
        fi
        mkdir -p "${maps_root}"
        mkdir "${mapping_dir}"
        printf 'map_name: %s\nstarted_at_utc: %s\n' \
            "${map_name}" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" \
            >"${mapping_marker}"

        visualize="false"
        if [[ "${option}" == "--visualize" ]]; then
            visualize="true"
            enable_local_display
        fi
        compose_arguments+=(
            --name "ultraviolet-odin1-mapping"
            --env "ODIN_MAP_NAME=${map_name}"
        )
        launch_command="ros2 launch ultraviolet_odin1_nav odin1_mapping.launch.py visualize:=${visualize} cloud_output:=/workspace/runtime/maps/${map_name}/source_cloud.pcd"
        ;;
    localization|planning|navigation)
        if [[ $# -lt 1 || $# -gt 2 ]]; then
            usage
            exit 2
        fi
        map_name="$1"
        option="${2:-}"
        validate_map_name "${map_name}"
        if [[ -n "${option}" && "${option}" != "--visualize" ]]; then
            echo "Unknown ${mode} option: ${option}"
            usage
            exit 2
        fi

        host_map="${repo_root}/runtime/maps/${map_name}/odin_map.bin"
        host_nav_map="${repo_root}/runtime/maps/${map_name}/nav2_map.yaml"
        if [[ ! -s "${host_map}" ]]; then
            echo "Saved Odin map is missing or empty: ${host_map}"
            exit 1
        fi
        if [[ ! -s "${host_nav_map}" ]]; then
            echo "Paired Nav2 map is missing or empty: ${host_nav_map}"
            echo "Old maps saved before paired map generation are not supported."
            exit 1
        fi
        template="${repo_root}/ros_ws/src/ultraviolet_odin1_nav/config/odin1_localization.yaml.in"
        generated_config="${repo_root}/runtime/maps/${map_name}/.odin1_localization.yaml"
        container_map="/workspace/runtime/maps/${map_name}/odin_map.bin"
        sed "s|__ODIN_MAP_PATH__|${container_map}|g" \
            "${template}" >"${generated_config}"

        visualize="false"
        if [[ "${option}" == "--visualize" ]]; then
            visualize="true"
            enable_local_display
        fi
        launch_file="odin1_localization.launch.py"
        container_name="ultraviolet-odin1-localization"
        if [[ "${mode}" == "planning" ]]; then
            launch_file="odin1_planning.launch.py"
            container_name="ultraviolet-odin1-planning"
        elif [[ "${mode}" == "navigation" ]]; then
            launch_file="odin1_navigation.launch.py"
            container_name="ultraviolet-odin1-navigation"
            echo "Navigation mode can publish /cmd_vel."
            echo "No project component forwards it to a chassis."
        fi
        compose_arguments+=(--name "${container_name}")
        launch_command="ros2 launch ultraviolet_odin1_nav ${launch_file} config_file:=/workspace/runtime/maps/${map_name}/.odin1_localization.yaml map_yaml:=/workspace/runtime/maps/${map_name}/nav2_map.yaml visualize:=${visualize}"
        ;;
    view-map)
        if [[ $# -ne 1 ]]; then
            usage
            exit 2
        fi
        map_name="$1"
        validate_map_name "${map_name}"
        host_cloud="${repo_root}/runtime/maps/${map_name}/source_cloud.pcd"
        host_nav_map="${repo_root}/runtime/maps/${map_name}/nav2_map.yaml"
        if [[ ! -s "${host_cloud}" ]]; then
            echo "Recorded map cloud is missing or empty: ${host_cloud}"
            echo "Old maps saved before cloud recording do not have this file."
            exit 1
        fi
        if [[ ! -s "${host_nav_map}" ]]; then
            echo "Nav2 occupancy map is missing or empty: ${host_nav_map}"
            echo "Old maps saved before occupancy conversion do not have this file."
            exit 1
        fi
        enable_local_display
        launch_command="ros2 launch ultraviolet_odin1_nav map_cloud_view.launch.py pcd_path:=/workspace/runtime/maps/${map_name}/source_cloud.pcd map_yaml:=/workspace/runtime/maps/${map_name}/nav2_map.yaml"
        ;;
    odometry)
        if [[ $# -ne 0 ]]; then
            echo "Odometry mode does not accept an option."
            usage
            exit 2
        fi
        launch_command="ros2 launch ultraviolet_odin1_nav odin1_bringup.launch.py"
        ;;
    *)
        echo "Unknown mode: ${mode}"
        usage
        exit 2
        ;;
esac

cd "${repo_root}"
"${docker_command[@]}" "${compose_arguments[@]}" ros bash -lc \
    "source /opt/ros/humble/setup.bash \
    && source /workspace/ros_ws/install/setup.bash \
    && ${launch_command}"
