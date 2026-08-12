#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage: ./scripts/save-map.sh MAP_NAME

Save the active Odin1 mapping session. Run this command on the Jetson host in
a second terminal while ./scripts/run.sh mapping MAP_NAME is still running.

MAP_NAME must start with a lowercase letter or number. It can contain only
lowercase letters, numbers, hyphens, and underscores.

Example:
  ./scripts/save-map.sh test_room
EOF
}

if [[ $# -ne 1 ]]; then
    usage
    exit 2
fi

case "$1" in
    -h|--help)
        usage
        exit 0
        ;;
esac

map_name="$1"
if [[ ! "${map_name}" =~ ^[a-z0-9][a-z0-9_-]{0,63}$ ]]; then
    echo "Invalid map name: ${map_name}"
    echo "Use 1 to 64 lowercase letters, numbers, hyphens, or underscores."
    exit 2
fi

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
project_package="${repo_root}/ros_ws/src/ultraviolet_odin1_nav"
maps_root="${repo_root}/runtime/maps"
target_dir="${maps_root}/${map_name}"
target_map="${target_dir}/odin_map.bin"
target_cloud="${target_dir}/source_cloud.pcd"
target_nav_image="${target_dir}/nav2_map.pgm"
target_nav_yaml="${target_dir}/nav2_map.yaml"
target_occupancy_config="${target_dir}/octomap_mapping.yaml"
source_occupancy_config="${project_package}/config/octomap_mapping.yaml"
target_mount_config="${target_dir}/odin1_test_mount.yaml"
source_mount_config="${project_package}/config/odin1_test_mount.yaml"
recording_marker="${target_dir}/.recording"
mapping_container_name="ultraviolet-odin1-mapping"
save_timeout_seconds=135
cloud_save_timeout_seconds=30
occupancy_save_timeout_seconds=60
docker_command=(docker)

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

if ! command -v flock >/dev/null 2>&1; then
    echo "The host flock command is required to prevent concurrent map saves."
    exit 1
fi

if ! command -v timeout >/dev/null 2>&1; then
    echo "The host timeout command is required for bounded map saves."
    exit 1
fi

if [[ ! -f "${source_occupancy_config}" ]]; then
    echo "The OctoMap configuration is missing:"
    echo "${source_occupancy_config}"
    exit 1
fi

if [[ ! -f "${source_mount_config}" ]]; then
    echo "The Odin1 mount configuration is missing:"
    echo "${source_mount_config}"
    exit 1
fi

mkdir -p "${maps_root}"
exec {map_save_lock_fd}>"${maps_root}/.save-map.lock"
if ! flock --nonblock "${map_save_lock_fd}"; then
    echo "Another map-save command is already running."
    exit 1
fi

if [[ ! -d "${target_dir}" || ! -f "${recording_marker}" ]]; then
    echo "No matching named mapping session was found: ${target_dir}"
    echo "Start it with: ./scripts/run.sh mapping ${map_name}"
    exit 1
fi

if [[ -e "${target_map}" ]]; then
    echo "Odin map already exists: ${target_map}"
    echo "This command does not overwrite maps."
    exit 1
fi

if ! "${docker_command[@]}" container inspect "${mapping_container_name}" \
    >/dev/null 2>&1; then
    echo "No active project mapping container was found."
    echo "Start mapping in another terminal with: ./scripts/run.sh mapping ${map_name}"
    exit 1
fi

container_running="$(
    "${docker_command[@]}" container inspect \
        --format '{{.State.Running}}' "${mapping_container_name}"
)"
if [[ "${container_running}" != "true" ]]; then
    echo "The project mapping container exists but is not running."
    echo "Start a new mapping session before saving a map."
    exit 1
fi

active_map="$("${docker_command[@]}" exec "${mapping_container_name}" \
    printenv ODIN_MAP_NAME 2>/dev/null || true)"
if [[ "${active_map}" != "${map_name}" ]]; then
    echo "The active mapping session is named '${active_map:-unknown}', not '${map_name}'."
    echo "Use the same map name in run.sh and save-map.sh."
    exit 1
fi

session_logs="$(
    "${docker_command[@]}" logs "${mapping_container_name}" 2>&1 || true
)"
if ! grep -q "Custom map mode: 1" <<<"${session_logs}"; then
    echo "The active container has not confirmed Odin1 mapping mode."
    echo "Check the mapping terminal before saving."
    exit 1
fi

if ! grep -q "Device ready and streams activated" <<<"${session_logs}"; then
    echo "The Odin1 driver is not ready. Wait for its ready message."
    exit 1
fi

if ! "${docker_command[@]}" exec "${mapping_container_name}" \
    test ! -e /tmp/odin_command.txt; then
    echo "The Odin1 driver already has a pending command. Wait and try again."
    exit 1
fi

echo "Saving the recorded map cloud..."
if ! cloud_save_response="$(
    timeout "${cloud_save_timeout_seconds}" \
        "${docker_command[@]}" exec "${mapping_container_name}" bash -lc \
        "source /opt/ros/humble/setup.bash \
        && source /workspace/ros_ws/install/setup.bash \
        && ros2 service call /map_cloud_recorder/save std_srvs/srv/Trigger '{}'" \
        2>&1
)"; then
    echo "The map-cloud recorder did not complete within ${cloud_save_timeout_seconds} seconds."
    echo "Check the mapping terminal for recorder errors."
    exit 1
fi

if ! grep -q 'success=True' <<<"${cloud_save_response}"; then
    echo "The map-cloud recorder rejected the save request."
    echo "${cloud_save_response}"
    exit 1
fi

if [[ ! -s "${target_cloud}" ]]; then
    echo "The recorder reported success, but the PCD is missing or empty:"
    echo "${target_cloud}"
    exit 1
fi

cp -- "${source_occupancy_config}" "${target_occupancy_config}"
cp -- "${source_mount_config}" "${target_mount_config}"

echo "Creating the Nav2 occupancy map..."
if ! occupancy_save_response="$(
    timeout "${occupancy_save_timeout_seconds}" \
        "${docker_command[@]}" exec "${mapping_container_name}" bash -lc \
        "source /opt/ros/humble/setup.bash \
        && source /workspace/ros_ws/install/setup.bash \
        && ros2 run nav2_map_server map_saver_cli \
            -t /mapping/occupancy \
            -f /workspace/runtime/maps/${map_name}/nav2_map \
            --fmt pgm \
            --mode trinary \
            --free 0.25 \
            --occ 0.65" \
        2>&1
)"; then
    echo "The live occupancy-map save failed."
    echo "${occupancy_save_response}"
    echo "The Odin map was not requested. Keep the mapping session open."
    exit 1
fi
echo "${occupancy_save_response}"

if [[ ! -s "${target_nav_image}" || ! -s "${target_nav_yaml}" ]]; then
    echo "Map Saver reported success, but a Nav2 map file is missing or empty."
    exit 1
fi

save_started_at="$(date -u +%Y-%m-%dT%H:%M:%S.%NZ)"

echo "Requesting map save: ${map_name}"
"${docker_command[@]}" exec "${mapping_container_name}" bash -lc \
    "printf '%s\n' 'set save_map 1' > /tmp/odin_command.txt"

completion_path=""
deadline=$((SECONDS + save_timeout_seconds))
next_progress=$((SECONDS + 10))

while (( SECONDS < deadline )); do
    if [[ "$(
        "${docker_command[@]}" container inspect \
            --format '{{.State.Running}}' "${mapping_container_name}" \
            2>/dev/null || true
    )" != "true" ]]; then
        echo "The mapping container stopped before the map transfer completed."
        exit 1
    fi

    recent_logs="$(
        "${docker_command[@]}" logs \
            --since "${save_started_at}" "${mapping_container_name}" 2>&1 \
            || true
    )"

    if grep -q "Map transfer failed" <<<"${recent_logs}"; then
        echo "The Odin1 driver reported a map transfer failure."
        grep "Map transfer failed" <<<"${recent_logs}" | tail -n 1
        exit 1
    fi

    if grep -q "Device not connected" <<<"${recent_logs}"; then
        echo "The Odin1 disconnected before it accepted the save request."
        exit 1
    fi

    if grep -q "Map transfer skipped" <<<"${recent_logs}"; then
        echo "The Odin1 driver skipped the map transfer."
        grep "Map transfer skipped" <<<"${recent_logs}" | tail -n 1
        exit 1
    fi

    if grep -q "Map transfer already in progress" <<<"${recent_logs}"; then
        echo "The Odin1 driver already has a map transfer in progress."
        exit 1
    fi

    completion_path="$(
        sed -n \
            's#.*Map transfer completed: \(/workspace/runtime/maps/[^[:space:]]*\.bin\).*#\1#p' \
            <<<"${recent_logs}" | tail -n 1
    )"
    if [[ -n "${completion_path}" ]]; then
        break
    fi

    if (( SECONDS >= next_progress )); then
        echo "Waiting for the Odin1 map transfer..."
        next_progress=$((next_progress + 10))
    fi
    sleep 1
done

if [[ -z "${completion_path}" ]]; then
    echo "Map save timed out after ${save_timeout_seconds} seconds."
    echo "Keep mapping open and inspect its terminal for a transfer error."
    exit 1
fi

raw_map_name="${completion_path##*/}"
expected_container_path="/workspace/runtime/maps/${raw_map_name}"
if [[ "${completion_path}" != "${expected_container_path}" \
    || "${raw_map_name}" == */* \
    || "${raw_map_name}" != *.bin ]]; then
    echo "The driver reported an unexpected map path: ${completion_path}"
    exit 1
fi

raw_map_path="${maps_root}/${raw_map_name}"
if [[ ! -s "${raw_map_path}" ]]; then
    echo "The driver reported success, but the map file is missing or empty:"
    echo "${raw_map_path}"
    exit 1
fi

mv -- "${raw_map_path}" "${target_map}"

driver_revision="$(
    git -C "${repo_root}/ros_ws/src/odin_ros_driver" rev-parse HEAD \
        2>/dev/null || printf 'unknown'
)"
saved_at_utc="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
{
    printf 'map_name: "%s"\n' "${map_name}"
    printf 'saved_at_utc: "%s"\n' "${saved_at_utc}"
    printf 'odin_map: "odin_map.bin"\n'
    printf 'source_cloud: "source_cloud.pcd"\n'
    printf 'source_cloud_frame: "odom"\n'
    printf 'source_cloud_voxel_size_m: 0.05\n'
    printf 'nav2_map_yaml: "nav2_map.yaml"\n'
    printf 'nav2_map_image: "nav2_map.pgm"\n'
    printf 'nav2_map_frame: "map"\n'
    printf 'occupancy_mapping_config: "octomap_mapping.yaml"\n'
    printf 'occupancy_mapping_mount_config: "odin1_test_mount.yaml"\n'
    printf 'occupancy_mapping_source: "/mapping/cloud_filtered"\n'
    printf 'occupancy_mapping_backend: "calibrated_octomap_server"\n'
    printf 'odin_driver_revision: "%s"\n' "${driver_revision}"
    printf 'map_format: "manifold_odin1_bin"\n'
} >"${target_dir}/metadata.yaml"
rm -- "${recording_marker}"

echo "Map transfer completed."
echo "Odin map: ${target_map}"
echo "Map cloud: ${target_cloud}"
echo "Nav2 map: ${target_nav_yaml}"
echo "Metadata: ${target_dir}/metadata.yaml"
echo "View the cloud later with: ./scripts/run.sh view-map ${map_name}"
echo "You can now stop the mapping session with Ctrl+C."
