#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage:
  ./scripts/run.sh mapping DEPLOYMENT_PROFILE [--visualize] [--camera] [--foxglove]
  ./scripts/run.sh localization DEPLOYMENT_PROFILE [--visualize] [--foxglove]
  ./scripts/run.sh planning DEPLOYMENT_PROFILE [--visualize] [--foxglove]
  ./scripts/run.sh navigation DEPLOYMENT_PROFILE [--visualize] [--foxglove] [--enable-chassis]
  ./scripts/run.sh view-map DEPLOYMENT_PROFILE
  ./scripts/run.sh odometry

Modes:
  mapping       Start Odin mapping and record the paired source cloud
  localization Load the paired Odin and Nav2 maps for saved-map localization
  planning      Preview a persistent Nav2 Goal without motion control
  navigation    Start the standard Nav2 replanning and control loop
  view-map      Show a saved source_cloud.pcd in local RViz without the Odin1
  odometry      Run the minimal profile-independent hardware diagnostic

DEPLOYMENT_PROFILE must be a YAML file inside this repository. The profile
selects one robot geometry, Odin1 mount, map, Nav2 settings, and mission goals.
Mapping uses an unbound profile under config/deployments/. Saved modes use
runtime/maps/MAP_NAME/deployment.yaml after save-map seals it.

--camera enables RGB only for a short mapping diagnostic. It adds significant
host load. Keep it off for the mapping-quality run.

--foxglove publishes the restricted bridge on Jetson 127.0.0.1:8765. Use an
SSH tunnel to connect. Only planning and navigation accept Foxglove goals.

--enable-chassis is valid only in navigation mode. It starts the pinned
external MCU bridge, passes its radar PTY into the ROS container, and forwards
bounded collision-monitored /cmd_vel output. Navigation does not command the
MCU without this explicit option.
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
resolved_dir=""
odin_hardware_lock_fd=""
mcu_bridge_pid=""
mcu_radar_link="${NYUSH_MCU_RADAR_LINK:-/tmp/nyush-rm-sentry-radar}"
mcu_container_device="/dev/nyush-rm-sentry-radar"
host_user="$(id -un)"

cleanup() {
    if [[ -n "${mcu_bridge_pid}" ]] \
        && kill -0 "${mcu_bridge_pid}" >/dev/null 2>&1; then
        kill -INT "${mcu_bridge_pid}" >/dev/null 2>&1 || true
        for _ in $(seq 1 30); do
            if ! kill -0 "${mcu_bridge_pid}" >/dev/null 2>&1; then
                break
            fi
            sleep 0.1
        done
        if kill -0 "${mcu_bridge_pid}" >/dev/null 2>&1; then
            kill -TERM "${mcu_bridge_pid}" >/dev/null 2>&1 || true
        fi
        wait "${mcu_bridge_pid}" >/dev/null 2>&1 || true
    fi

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

    # Remove only the generated per-run directory made by this invocation.
    if [[ -n "${resolved_dir}" && -d "${resolved_dir}" ]]; then
        case "${resolved_dir}" in
            "${repo_root}/runtime/deployments/.run-"*)
                rm -r -- "${resolved_dir}"
                ;;
        esac
    fi
}
trap cleanup EXIT

enable_mcu_bridge() {
    local bridge_script
    local expected_hash_file
    local expected_hash
    local actual_hash
    local radar_device
    local -a bridge_command

    bridge_script="${NYUSH_MCU_BRIDGE_SCRIPT:-${repo_root}/../controls_typec/scripts/sentry_bridge.py}"
    expected_hash_file="${repo_root}/config/mcu_bridge.sha256"
    if [[ ! -f "${bridge_script}" || ! -r "${bridge_script}" ]]; then
        echo "The external MCU bridge script is missing:"
        echo "${bridge_script}"
        echo "Clone controls_typec beside this repository or set NYUSH_MCU_BRIDGE_SCRIPT."
        exit 1
    fi
    if [[ ! -s "${expected_hash_file}" ]]; then
        echo "The pinned MCU bridge checksum is missing: ${expected_hash_file}"
        exit 1
    fi
    read -r expected_hash <"${expected_hash_file}"
    actual_hash="$(sha256sum "${bridge_script}" | awk '{print $1}')"
    if [[ ! "${expected_hash}" =~ ^[0-9a-f]{64}$ ]] \
        || [[ "${actual_hash}" != "${expected_hash}" ]]; then
        echo "The external MCU bridge does not match the reviewed version."
        echo "Expected SHA-256: ${expected_hash}"
        echo "Actual SHA-256:   ${actual_hash}"
        exit 1
    fi
    if ! python3 -c 'import serial' >/dev/null 2>&1; then
        echo "The Jetson host needs Python pyserial for the external MCU bridge."
        exit 1
    fi

    bridge_command=(
        python3 "${bridge_script}"
        --radar-link "${mcu_radar_link}"
    )
    if [[ -n "${NYUSH_MCU_PORT:-}" ]]; then
        bridge_command+=(--port "${NYUSH_MCU_PORT}")
    fi
    "${bridge_command[@]}" &
    mcu_bridge_pid="$!"

    radar_device=""
    for _ in $(seq 1 50); do
        if ! kill -0 "${mcu_bridge_pid}" >/dev/null 2>&1; then
            wait "${mcu_bridge_pid}" || true
            echo "The external MCU bridge exited before its radar PTY was ready."
            exit 1
        fi
        if [[ -L "${mcu_radar_link}" ]]; then
            radar_device="$(readlink -f "${mcu_radar_link}")"
            if [[ -c "${radar_device}" ]]; then
                break
            fi
        fi
        sleep 0.1
    done
    if [[ -z "${radar_device}" || ! -c "${radar_device}" ]]; then
        echo "The external MCU bridge did not create a valid radar PTY."
        exit 1
    fi

    compose_arguments+=(--volume "${radar_device}:${mcu_container_device}")
    echo "MCU bridge ready: ${mcu_radar_link}"
}

resolve_profile_path() {
    local requested_path="$1"
    local candidate

    if [[ "${requested_path}" = /* ]]; then
        candidate="${requested_path}"
    else
        candidate="${repo_root}/${requested_path}"
    fi
    if [[ ! -f "${candidate}" || ! -s "${candidate}" ]]; then
        echo "Deployment profile is missing or empty: ${candidate}"
        exit 1
    fi
    profile_host="$(realpath -- "${candidate}")"
    case "${profile_host}" in
        "${repo_root}/"*) ;;
        *)
            echo "The deployment profile must be inside this repository:"
            echo "${profile_host}"
            exit 1
            ;;
    esac

    profile_relative="${profile_host#"${repo_root}/"}"
    if [[ ! "${profile_relative}" =~ ^[A-Za-z0-9._/-]+$ ]]; then
        echo "Deployment profile path contains unsupported characters:"
        echo "${profile_relative}"
        exit 1
    fi
    profile_container="/workspace/${profile_relative}"
}

container_path_to_host() {
    local container_path="$1"
    local candidate
    local normalized

    case "${container_path}" in
        /workspace/*) ;;
        *)
            echo "Deployment resolver returned a path outside /workspace:" >&2
            echo "${container_path}" >&2
            return 1
            ;;
    esac
    candidate="${repo_root}/${container_path#/workspace/}"
    normalized="$(realpath -m -- "${candidate}")"
    case "${normalized}" in
        "${repo_root}/"*)
            printf '%s\n' "${normalized}"
            ;;
        *)
            echo "Deployment resolver path escapes this repository:" >&2
            echo "${container_path}" >&2
            return 1
            ;;
    esac
}

materialize_profile() {
    local requested_path="$1"
    local resolved_dir_relative
    local resolved_dir_container
    local resolver_command
    local resolver_output
    local manifest_path
    local manifest_output
    local expected_map_dir
    local resolver_install
    local -a manifest_values

    resolver_install="${repo_root}/ros_ws/install/ultraviolet_odin1_nav/lib/ultraviolet_odin1_nav/deployment_profile.py"
    if [[ ! -x "${resolver_install}" && ! -L "${resolver_install}" ]]; then
        echo "The deployment profile resolver has not been built."
        echo "Run ./scripts/build.sh first."
        exit 1
    fi
    resolve_profile_path "${requested_path}"

    mkdir -p "${repo_root}/runtime/deployments"
    resolved_dir="$(mktemp -d \
        "${repo_root}/runtime/deployments/.run-${mode}.XXXXXX")"
    resolved_dir_relative="${resolved_dir#"${repo_root}/"}"
    resolved_dir_container="/workspace/${resolved_dir_relative}"

    printf -v resolver_command \
        'source /opt/ros/humble/setup.bash && source /workspace/ros_ws/install/setup.bash && ros2 run ultraviolet_odin1_nav deployment_profile.py materialize %q --mode %q --output-dir %q' \
        "${profile_container}" "${mode}" "${resolved_dir_container}"
    if ! resolver_output="$(
        cd "${repo_root}"
        "${docker_command[@]}" compose run --rm -T ros bash -lc \
            "${resolver_command}"
    )"; then
        echo "Deployment profile validation failed: ${profile_relative}"
        exit 1
    fi

    manifest_path="${resolved_dir}/manifest.json"
    if [[ ! -s "${manifest_path}" ]]; then
        echo "The deployment resolver did not create manifest.json."
        if [[ -n "${resolver_output}" ]]; then
            echo "Resolver output: ${resolver_output}"
        fi
        exit 1
    fi

    if ! manifest_output="$(python3 - "${manifest_path}" "${mode}" <<'PY'
import json
from pathlib import Path
import sys

path = Path(sys.argv[1])
expected_mode = sys.argv[2]
try:
    manifest = json.loads(path.read_text(encoding="utf-8"))
    map_data = manifest["map"]
    overlays = manifest["overlays"]
    values = [
        manifest["profile_id"],
        manifest["mode"],
        map_data["name"],
        map_data["directory"],
        map_data["bound"],
        map_data["odin_map"],
        map_data["nav2_map"],
        map_data["image"],
        map_data["source_cloud"],
        overlays["mount"],
        overlays["octomap"],
        overlays["planner"],
        overlays["nav2"],
    ]
except (OSError, json.JSONDecodeError, KeyError, TypeError) as error:
    raise SystemExit(f"Invalid deployment manifest: {error}")

if manifest.get("schema_version") != 1:
    raise SystemExit("Invalid deployment manifest: unsupported schema_version")
if values[1] != expected_mode:
    raise SystemExit("Invalid deployment manifest: mode does not match the request")
for value in values:
    if isinstance(value, bool):
        value = "true" if value else "false"
    elif not isinstance(value, str):
        raise SystemExit("Invalid deployment manifest: value has the wrong type")
    if not value or "\n" in value or "\r" in value:
        raise SystemExit("Invalid deployment manifest: value is empty or multiline")
    print(value)
PY
    )"; then
        exit 1
    fi
    mapfile -t manifest_values <<<"${manifest_output}"
    if [[ "${#manifest_values[@]}" -ne 13 ]]; then
        echo "Invalid deployment manifest: expected 13 resolved values."
        exit 1
    fi

    profile_id="${manifest_values[0]}"
    map_name="${manifest_values[2]}"
    map_dir_container="${manifest_values[3]}"
    map_bound="${manifest_values[4]}"
    odin_map_container="${manifest_values[5]}"
    nav2_map_container="${manifest_values[6]}"
    nav2_image_container="${manifest_values[7]}"
    source_cloud_container="${manifest_values[8]}"
    mount_overlay_container="${manifest_values[9]}"
    octomap_overlay_container="${manifest_values[10]}"
    planner_overlay_container="${manifest_values[11]}"
    nav2_overlay_container="${manifest_values[12]}"

    if [[ ! "${profile_id}" =~ ^[0-9a-f]{64}$ ]]; then
        echo "Invalid deployment manifest: profile_id is not a SHA-256 value."
        exit 1
    fi
    validate_map_name "${map_name}"
    if [[ "${map_bound}" != "true" && "${map_bound}" != "false" ]]; then
        echo "Invalid deployment manifest: map.bound must be true or false."
        exit 1
    fi

    map_dir_host="$(container_path_to_host "${map_dir_container}")"
    odin_map_host="$(container_path_to_host "${odin_map_container}")"
    nav2_map_host="$(container_path_to_host "${nav2_map_container}")"
    nav2_image_host="$(container_path_to_host "${nav2_image_container}")"
    source_cloud_host="$(container_path_to_host "${source_cloud_container}")"
    mount_overlay_host="$(container_path_to_host "${mount_overlay_container}")"
    octomap_overlay_host="$(container_path_to_host "${octomap_overlay_container}")"
    planner_overlay_host="$(container_path_to_host "${planner_overlay_container}")"
    nav2_overlay_host="$(container_path_to_host "${nav2_overlay_container}")"

    expected_map_dir="${repo_root}/runtime/maps/${map_name}"
    if [[ "${map_dir_host}" != "${expected_map_dir}" ]]; then
        echo "Deployment map directory must be runtime/maps/${map_name}."
        echo "Resolver returned: ${map_dir_host}"
        exit 1
    fi
    if [[ "${odin_map_host}" != "${map_dir_host}/odin_map.bin" \
        || "${nav2_map_host}" != "${map_dir_host}/nav2_map.yaml" \
        || "${nav2_image_host}" != "${map_dir_host}/nav2_map.pgm" \
        || "${source_cloud_host}" != "${map_dir_host}/source_cloud.pcd" ]]; then
        echo "Deployment resolver returned a nonstandard map artifact path."
        exit 1
    fi
    for generated_file in \
        "${mount_overlay_host}" \
        "${octomap_overlay_host}" \
        "${planner_overlay_host}" \
        "${nav2_overlay_host}"; do
        if [[ ! -s "${generated_file}" ]]; then
            echo "Deployment resolver output is missing or empty:"
            echo "${generated_file}"
            exit 1
        fi
        case "${generated_file}" in
            "${resolved_dir}/"*) ;;
            *)
                echo "Deployment resolver output is outside its run directory:"
                echo "${generated_file}"
                exit 1
                ;;
        esac
    done

    compose_arguments+=(
        --env "ODIN_PROFILE_ID=${profile_id}"
        --env "ODIN_MAP_NAME=${map_name}"
        --env "ODIN_DEPLOYMENT_PROFILE=${profile_container}"
        --env "ODIN_PROFILE_OUTPUT_DIR=${resolved_dir_container}"
    )
}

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

enable_foxglove() {
    compose_arguments+=(--publish "127.0.0.1:8765:8765")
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
    mapping|localization|planning|navigation|odometry)
        if ! command -v flock >/dev/null 2>&1; then
            echo "The host flock command is required to protect Odin1 USB access."
            exit 1
        fi
        mkdir -p "${repo_root}/runtime"
        exec {odin_hardware_lock_fd}>"${repo_root}/runtime/.odin1-hardware.lock"
        if ! flock --nonblock "${odin_hardware_lock_fd}"; then
            echo "Another project hardware mode already owns the Odin1."
            echo "Stop mapping, localization, planning, navigation, or odometry first."
            exit 1
        fi
        ;;
esac

case "${mode}" in
    mapping)
        if [[ $# -lt 1 || $# -gt 4 ]]; then
            usage
            exit 2
        fi
        profile_argument="$1"
        shift
        visualize="false"
        camera="false"
        foxglove="false"
        for option in "$@"; do
            case "${option}" in
                --visualize) visualize="true" ;;
                --camera) camera="true" ;;
                --foxglove) foxglove="true" ;;
                *)
                    echo "Unknown mapping option: ${option}"
                    usage
                    exit 2
                    ;;
            esac
        done
        materialize_profile "${profile_argument}"
        if [[ "${map_bound}" != "false" ]]; then
            echo "Mapping requires an unbound deployment profile."
            echo "This profile is already sealed to map: ${map_name}"
            exit 1
        fi

        maps_root="$(dirname -- "${map_dir_host}")"
        mapping_dir="${map_dir_host}"
        mapping_marker="${mapping_dir}/.recording"
        if [[ -e "${mapping_dir}" ]]; then
            echo "Map destination already exists: ${mapping_dir}"
            echo "Choose another map name. Mapping does not overwrite data."
            exit 1
        fi
        mkdir -p "${maps_root}"
        mkdir "${mapping_dir}"
        printf 'map_name: %s\nprofile_id: %s\nprofile_path: "%s"\nstarted_at_utc: "%s"\n' \
            "${map_name}" "${profile_id}" "${profile_relative}" \
            "$(date -u +%Y-%m-%dT%H:%M:%SZ)" \
            >"${mapping_marker}"

        if [[ "${visualize}" == "true" ]]; then
            enable_local_display
        fi
        if [[ "${foxglove}" == "true" ]]; then
            enable_foxglove
        fi
        mapping_config_argument=""
        if [[ "${camera}" == "true" ]]; then
            mapping_template="${repo_root}/ros_ws/src/ultraviolet_odin1_nav/config/odin1_mapping.yaml"
            mapping_config_host="${resolved_dir}/odin1_mapping_camera.yaml"
            mapping_config_container="/workspace/${mapping_config_host#"${repo_root}/"}"
            python3 - "${mapping_template}" "${mapping_config_host}" <<'PY'
from pathlib import Path
import sys

source = Path(sys.argv[1])
target = Path(sys.argv[2])
text = source.read_text(encoding="utf-8")
for key in ("sendrgbcompressed", "sendrgb"):
    old = f"  {key}: 0"
    new = f"  {key}: 1"
    if text.count(old) != 1:
        raise SystemExit(f"Expected one disabled {key} setting in {source}")
    text = text.replace(old, new)
target.write_text(text, encoding="utf-8")
PY
            if [[ ! -s "${mapping_config_host}" || -L "${mapping_config_host}" ]]; then
                echo "Could not create the temporary camera mapping configuration."
                exit 1
            fi
            mapping_config_argument=" config_file:=${mapping_config_container}"
            echo "Odin RGB is enabled for this diagnostic run."
        fi
        compose_arguments+=(
            --name "ultraviolet-odin1-mapping"
        )
        launch_command="ros2 launch ultraviolet_odin1_nav odin1_mapping.launch.py visualize:=${visualize} foxglove:=${foxglove} cloud_output:=${source_cloud_container} mount_config:=${mount_overlay_container} occupancy_config:=${octomap_overlay_container}${mapping_config_argument}"
        ;;
    localization|planning|navigation)
        if [[ $# -lt 1 || $# -gt 4 ]]; then
            usage
            exit 2
        fi
        profile_argument="$1"
        shift
        visualize="false"
        foxglove="false"
        enable_chassis="false"
        for option in "$@"; do
            case "${option}" in
                --visualize) visualize="true" ;;
                --foxglove) foxglove="true" ;;
                --enable-chassis)
                    if [[ "${mode}" != "navigation" ]]; then
                        echo "--enable-chassis is valid only in navigation mode."
                        exit 2
                    fi
                    enable_chassis="true"
                    ;;
                *)
                    echo "Unknown ${mode} option: ${option}"
                    usage
                    exit 2
                    ;;
            esac
        done
        materialize_profile "${profile_argument}"
        if [[ "${map_bound}" != "true" ]]; then
            echo "${mode} requires a profile sealed to a saved map."
            exit 1
        fi

        if [[ ! -s "${odin_map_host}" ]]; then
            echo "Saved Odin map is missing or empty: ${odin_map_host}"
            exit 1
        fi
        if [[ ! -s "${nav2_map_host}" ]]; then
            echo "Paired Nav2 map is missing or empty: ${nav2_map_host}"
            echo "Old maps saved before paired map generation are not supported."
            exit 1
        fi
        template="${repo_root}/ros_ws/src/ultraviolet_odin1_nav/config/odin1_localization.yaml.in"
        generated_config="${resolved_dir}/odin1_localization.yaml"
        generated_config_container="/workspace/${generated_config#"${repo_root}/"}"
        if [[ ! -s "${template}" || -L "${template}" ]]; then
            echo "The Odin localization configuration template is missing or invalid."
            exit 1
        fi
        if ! (set -o noclobber; sed \
            "s|__ODIN_MAP_PATH__|${odin_map_container}|g" \
            "${template}" >"${generated_config}"); then
            echo "Could not create the per-run Odin localization configuration."
            exit 1
        fi
        if [[ ! -s "${generated_config}" || -L "${generated_config}" ]]; then
            echo "The per-run Odin localization configuration is invalid."
            exit 1
        fi

        if [[ "${visualize}" == "true" ]]; then
            enable_local_display
        fi
        if [[ "${foxglove}" == "true" ]]; then
            enable_foxglove
        fi
        launch_file="odin1_localization.launch.py"
        container_name="ultraviolet-odin1-localization"
        profile_params_argument=""
        if [[ "${mode}" == "planning" ]]; then
            launch_file="odin1_planning.launch.py"
            container_name="ultraviolet-odin1-planning"
            profile_params_argument=" profile_params:=${planner_overlay_container}"
        elif [[ "${mode}" == "navigation" ]]; then
            launch_file="odin1_navigation.launch.py"
            container_name="ultraviolet-odin1-navigation"
            profile_params_argument=" profile_params:=${nav2_overlay_container}"
            echo "Navigation mode can publish /cmd_vel."
            if [[ "${enable_chassis}" == "true" ]]; then
                enable_mcu_bridge
                profile_params_argument+=" enable_chassis:=true mcu_radar_device:=${mcu_container_device}"
                echo "Chassis output is enabled with bounded MCU commands."
            else
                echo "Chassis output is disabled. Add --enable-chassis only after the movement checks."
            fi
        fi
        compose_arguments+=(--name "${container_name}")
        launch_command="ros2 launch ultraviolet_odin1_nav ${launch_file} config_file:=${generated_config_container} map_yaml:=${nav2_map_container} mount_config:=${mount_overlay_container} visualize:=${visualize} foxglove:=${foxglove}${profile_params_argument}"
        ;;
    view-map)
        if [[ $# -ne 1 ]]; then
            usage
            exit 2
        fi
        profile_argument="$1"
        materialize_profile "${profile_argument}"
        if [[ "${map_bound}" != "true" ]]; then
            echo "view-map requires a profile sealed to a saved map."
            exit 1
        fi
        if [[ ! -s "${source_cloud_host}" ]]; then
            echo "Recorded map cloud is missing or empty: ${source_cloud_host}"
            echo "Old maps saved before cloud recording do not have this file."
            exit 1
        fi
        if [[ ! -s "${nav2_map_host}" ]]; then
            echo "Nav2 occupancy map is missing or empty: ${nav2_map_host}"
            echo "Old maps saved before occupancy conversion do not have this file."
            exit 1
        fi
        enable_local_display
        launch_command="ros2 launch ultraviolet_odin1_nav map_cloud_view.launch.py pcd_path:=${source_cloud_container} map_yaml:=${nav2_map_container}"
        ;;
    odometry)
        if [[ $# -ne 0 ]]; then
            echo "Odometry mode does not accept an option."
            usage
            exit 2
        fi
        compose_arguments+=(--name "ultraviolet-odin1-odometry")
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
