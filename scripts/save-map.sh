#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage: ./scripts/save-map.sh DEPLOYMENT_PROFILE

Save and seal the active Odin1 mapping session. Start this command on the Jetson
host in a second terminal while the mapping command is still running:

  ./scripts/run.sh mapping DEPLOYMENT_PROFILE [--visualize]

Use the same unbound profile for both commands. The saved, map-bound profile
is runtime/maps/MAP_NAME/deployment.yaml.

Example:
  ./scripts/save-map.sh config/deployments/current_test_setup.yaml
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

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
maps_root="${repo_root}/runtime/maps"
mapping_container_name="ultraviolet-odin1-mapping"
save_timeout_seconds=135
cloud_save_timeout_seconds=30
occupancy_save_timeout_seconds=60
docker_command=(docker)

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
            echo "A mapping-session path is outside /workspace:" >&2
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
            echo "A mapping-session path escapes this repository:" >&2
            echo "${container_path}" >&2
            return 1
            ;;
    esac
}

read_container_environment() {
    local variable="$1"

    "${docker_command[@]}" exec "${mapping_container_name}" \
        printenv "${variable}" 2>/dev/null || true
}

resolve_profile_path "$1"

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
resolver_install="${repo_root}/ros_ws/install/ultraviolet_odin1_nav/lib/ultraviolet_odin1_nav/deployment_profile.py"
if [[ ! -x "${resolver_install}" && ! -L "${resolver_install}" ]]; then
    echo "The deployment profile resolver has not been built."
    echo "Run ./scripts/build.sh first."
    exit 1
fi

mkdir -p "${maps_root}"
exec {map_save_lock_fd}>"${maps_root}/.save-map.lock"
if ! flock --nonblock "${map_save_lock_fd}"; then
    echo "Another map-save command is already running."
    exit 1
fi

if ! "${docker_command[@]}" container inspect "${mapping_container_name}" \
    >/dev/null 2>&1; then
    echo "No active project mapping container was found."
    echo "Start mapping in another terminal with the same deployment profile."
    exit 1
fi
container_running="$(
    "${docker_command[@]}" container inspect \
        --format '{{.State.Running}}' "${mapping_container_name}"
)"
if [[ "${container_running}" != "true" ]]; then
    echo "The project mapping container exists but is not running."
    exit 1
fi

active_profile_id="$(read_container_environment ODIN_PROFILE_ID)"
active_profile_path="$(read_container_environment ODIN_DEPLOYMENT_PROFILE)"
active_map="$(read_container_environment ODIN_MAP_NAME)"
active_output_dir="$(read_container_environment ODIN_PROFILE_OUTPUT_DIR)"

if [[ ! "${active_profile_id}" =~ ^[0-9a-f]{64}$ ]]; then
    echo "The active mapping container has no valid ODIN_PROFILE_ID."
    exit 1
fi
if [[ "${active_profile_path}" != "${profile_container}" ]]; then
    echo "The active mapping container uses a different deployment profile."
    echo "Active: ${active_profile_path:-unknown}"
    echo "Given:  ${profile_container}"
    exit 1
fi
if [[ ! "${active_map}" =~ ^[a-z0-9][a-z0-9_-]{0,63}$ ]]; then
    echo "The active mapping container has no valid ODIN_MAP_NAME."
    exit 1
fi
if [[ ! "${active_output_dir}" \
    =~ ^/workspace/runtime/deployments/\.run-mapping\.[A-Za-z0-9]+$ ]]; then
    echo "The active mapping container has an invalid ODIN_PROFILE_OUTPUT_DIR."
    exit 1
fi

active_output_host="$(container_path_to_host "${active_output_dir}")"
expected_active_output_host="${repo_root}/${active_output_dir#/workspace/}"
if [[ "${active_output_host}" != "${expected_active_output_host}" ]]; then
    echo "The active deployment output directory resolves through a link."
    exit 1
fi
active_manifest="${active_output_host}/manifest.json"
if [[ ! -s "${active_manifest}" || -L "${active_manifest}" ]]; then
    echo "The active deployment manifest is missing or empty:"
    echo "${active_manifest}"
    exit 1
fi

if ! manifest_output="$(python3 - \
    "${active_manifest}" \
    "${active_profile_id}" \
    "${active_map}" \
    "${active_output_dir}" <<'PY'
import json
import math
from pathlib import Path
import re
import sys

path = Path(sys.argv[1])
expected_profile_id = sys.argv[2]
expected_map_name = sys.argv[3]
expected_output = sys.argv[4]

try:
    manifest = json.loads(path.read_text(encoding="utf-8"))
    mapping = manifest["mapping"]
    map_saver = mapping["map_saver"]
    map_data = manifest["map"]
    overlays = manifest["overlays"]
except (OSError, json.JSONDecodeError, KeyError, TypeError) as error:
    raise SystemExit(f"Invalid active deployment manifest: {error}")

if manifest.get("schema_version") != 1 or manifest.get("mode") != "mapping":
    raise SystemExit("Invalid active deployment manifest: wrong schema or mode")
profile_id = manifest.get("profile_id")
mapping_id = manifest.get("mapping_configuration_id")
if profile_id != expected_profile_id:
    raise SystemExit("Invalid active deployment manifest: profile_id mismatch")
if not isinstance(mapping_id, str) or not re.fullmatch(r"[0-9a-f]{64}", mapping_id):
    raise SystemExit("Invalid active deployment manifest: mapping identity")
if map_data.get("name") != expected_map_name or map_data.get("bound") is not False:
    raise SystemExit("Invalid active deployment manifest: map identity or binding")

map_dir = f"/workspace/runtime/maps/{expected_map_name}"
expected_map_values = {
    "directory": map_dir,
    "odin_map": f"{map_dir}/odin_map.bin",
    "nav2_map": f"{map_dir}/nav2_map.yaml",
    "image": f"{map_dir}/nav2_map.pgm",
    "source_cloud": f"{map_dir}/source_cloud.pcd",
}
for key, expected in expected_map_values.items():
    if map_data.get(key) != expected:
        raise SystemExit(f"Invalid active deployment manifest: map.{key}")

expected_overlays = {
    "mount": f"{expected_output}/mount.yaml",
    "octomap": f"{expected_output}/octomap.yaml",
    "planner": f"{expected_output}/planner.yaml",
    "nav2": f"{expected_output}/nav2.yaml",
}
if overlays != expected_overlays:
    raise SystemExit("Invalid active deployment manifest: overlay paths")

recording_voxel = mapping.get("recording_voxel_size_m")
free_threshold = map_saver.get("free_threshold")
occupied_threshold = map_saver.get("occupied_threshold")
values = (recording_voxel, free_threshold, occupied_threshold)
if any(isinstance(value, bool) or not isinstance(value, (int, float)) for value in values):
    raise SystemExit("Invalid active deployment manifest: save values are not numbers")
values = tuple(float(value) for value in values)
if not all(math.isfinite(value) for value in values):
    raise SystemExit("Invalid active deployment manifest: save values are not finite")
if values[0] <= 0.0:
    raise SystemExit("Invalid active deployment manifest: recording voxel size")
if not 0.0 <= values[1] < values[2] <= 1.0:
    raise SystemExit("Invalid active deployment manifest: map saver thresholds")

output = [
    profile_id,
    mapping_id,
    expected_map_name,
    *expected_map_values.values(),
    expected_overlays["mount"],
    expected_overlays["octomap"],
    *(format(value, ".17g") for value in values),
]
for value in output:
    if not isinstance(value, str) or not value or "\n" in value or "\r" in value:
        raise SystemExit("Invalid active deployment manifest: unsafe output value")
    print(value)
PY
)"; then
    exit 1
fi
mapfile -t manifest_values <<<"${manifest_output}"
if [[ "${#manifest_values[@]}" -ne 13 ]]; then
    echo "Invalid active deployment manifest: expected 13 save values."
    exit 1
fi

manifest_profile_id="${manifest_values[0]}"
mapping_configuration_id="${manifest_values[1]}"
map_name="${manifest_values[2]}"
map_dir_container="${manifest_values[3]}"
odin_map_container="${manifest_values[4]}"
nav2_map_container="${manifest_values[5]}"
nav2_image_container="${manifest_values[6]}"
source_cloud_container="${manifest_values[7]}"
mount_overlay_container="${manifest_values[8]}"
octomap_overlay_container="${manifest_values[9]}"
recording_voxel_size="${manifest_values[10]}"
free_threshold="${manifest_values[11]}"
occupied_threshold="${manifest_values[12]}"

target_dir="$(container_path_to_host "${map_dir_container}")"
target_map="$(container_path_to_host "${odin_map_container}")"
target_nav_yaml="$(container_path_to_host "${nav2_map_container}")"
target_nav_image="$(container_path_to_host "${nav2_image_container}")"
target_cloud="$(container_path_to_host "${source_cloud_container}")"
mount_overlay_host="$(container_path_to_host "${mount_overlay_container}")"
octomap_overlay_host="$(container_path_to_host "${octomap_overlay_container}")"
target_mount_config="${target_dir}/resolved_mount.yaml"
target_mapping_config="${target_dir}/resolved_mapping.yaml"
target_deployment="${target_dir}/deployment.yaml"
target_metadata="${target_dir}/metadata.yaml"
recording_marker="${target_dir}/.recording"

if [[ "${target_dir}" != "${maps_root}/${map_name}" ]]; then
    echo "The reserved map directory resolves through a link."
    exit 1
fi

if [[ "${active_map}" != "${map_name}" \
    || "${manifest_profile_id}" != "${active_profile_id}" ]]; then
    echo "The active environment and deployment manifest do not match."
    exit 1
fi
for generated_file in "${mount_overlay_host}" "${octomap_overlay_host}"; do
    if [[ ! -s "${generated_file}" ]]; then
        echo "The active deployment overlay is missing or empty:"
        echo "${generated_file}"
        exit 1
    fi
    case "${generated_file}" in
        "${active_output_host}/"*) ;;
        *)
            echo "The active deployment overlay is outside its output directory."
            exit 1
            ;;
    esac
done

if ! source_cloud_frame="$(python3 - \
    "${octomap_overlay_host}" "${recording_voxel_size}" <<'PY'
import math
from pathlib import Path
import re
import sys
import yaml

try:
    overlay = yaml.safe_load(Path(sys.argv[1]).read_text(encoding="utf-8"))
    recorder = overlay["map_cloud_recorder"]["ros__parameters"]
    octomap = overlay["octomap_server"]["ros__parameters"]
    target_frame = recorder["target_frame"]
    voxel_size = recorder["voxel_size"]
except (OSError, UnicodeError, yaml.YAMLError, KeyError, TypeError) as error:
    raise SystemExit(f"Invalid active mapping overlay: {error}")
if not isinstance(target_frame, str) or not re.fullmatch(
    r"[A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z0-9_]+)*", target_frame
):
    raise SystemExit("Invalid active mapping overlay: target_frame")
if octomap.get("frame_id") != target_frame:
    raise SystemExit("Invalid active mapping overlay: frame mismatch")
if isinstance(voxel_size, bool) or not isinstance(voxel_size, (int, float)):
    raise SystemExit("Invalid active mapping overlay: recorder voxel size")
if not math.isclose(
    float(voxel_size), float(sys.argv[2]), rel_tol=0.0, abs_tol=1e-12
):
    raise SystemExit("Invalid active mapping overlay: recorder voxel mismatch")
print(target_frame)
PY
)"; then
    exit 1
fi

if [[ ! -d "${target_dir}" || ! -f "${recording_marker}" \
    || -L "${recording_marker}" ]]; then
    echo "No matching deployment mapping reservation was found: ${target_dir}"
    exit 1
fi
if ! marker_output="$(python3 - \
    "${recording_marker}" \
    "${map_name}" \
    "${active_profile_id}" \
    "${profile_relative}" <<'PY'
from datetime import datetime, timezone
from pathlib import Path
import re
import sys
import yaml

path = Path(sys.argv[1])
try:
    marker = yaml.safe_load(path.read_text(encoding="utf-8"))
except (OSError, UnicodeError, yaml.YAMLError) as error:
    raise SystemExit(f"Invalid mapping reservation: {error}")
if not isinstance(marker, dict) or set(marker) != {
    "map_name", "profile_id", "profile_path", "started_at_utc"
}:
    raise SystemExit("Invalid mapping reservation: unexpected fields")
expected = {
    "map_name": sys.argv[2],
    "profile_id": sys.argv[3],
    "profile_path": sys.argv[4],
}
for key, value in expected.items():
    if marker.get(key) != value:
        raise SystemExit(f"Invalid mapping reservation: {key} mismatch")
started = marker.get("started_at_utc")
# PyYAML resolves an unquoted ISO-8601 scalar to datetime. Accept that legacy
# reservation form so an active mapping session can still be saved. New
# reservations quote the scalar and arrive here as strings.
if isinstance(started, datetime):
    if started.tzinfo is None or started.utcoffset() is None:
        raise SystemExit("Invalid mapping reservation: started_at_utc")
    started = started.astimezone(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
if not isinstance(started, str) or not re.fullmatch(
    r"[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}Z", started
):
    raise SystemExit("Invalid mapping reservation: started_at_utc")
print(started)
PY
)"; then
    exit 1
fi
mapping_started_at="${marker_output}"

session_token="${active_output_dir##*/}"
session_token="${session_token#.run-mapping.}"
if [[ ! "${session_token}" =~ ^[A-Za-z0-9]+$ ]]; then
    echo "The active mapping session has an invalid save token."
    exit 1
fi
staging_name=".save-${session_token}"
staging_dir="${target_dir}/${staging_name}"
staging_dir_container="${map_dir_container}/${staging_name}"
stage_session="${staging_dir}/session.yaml"
stage_map="${staging_dir}/odin_map.bin"
stage_cloud="${staging_dir}/source_cloud.pcd"
stage_nav_yaml="${staging_dir}/nav2_map.yaml"
stage_nav_image="${staging_dir}/nav2_map.pgm"
stage_mount_config="${staging_dir}/resolved_mount.yaml"
stage_mapping_config="${staging_dir}/resolved_mapping.yaml"
stage_deployment="${staging_dir}/deployment.yaml"
stage_metadata="${staging_dir}/metadata.yaml"
stage_deployment_container="${staging_dir_container}/deployment.yaml"
stage_deployment_lock="${staging_dir}/.deployment.yaml.lock"
stage_session_temporary="${stage_session}.tmp"

while IFS= read -r -d '' entry; do
    entry_name="${entry##*/}"
    case "${entry_name}" in
        .recording|"${staging_name}"|odin_map.bin|source_cloud.pcd|\
            nav2_map.yaml|nav2_map.pgm|deployment.yaml|resolved_mount.yaml|\
            resolved_mapping.yaml|metadata.yaml)
            ;;
        *)
            echo "The map directory contains data that this command will not overwrite:"
            echo "${entry}"
            exit 1
            ;;
    esac
done < <(find "${target_dir}" -mindepth 1 -maxdepth 1 -print0)

if [[ -e "${staging_dir}" && ( ! -d "${staging_dir}" || -L "${staging_dir}" ) ]]; then
    echo "The private save staging path is not a regular directory:"
    echo "${staging_dir}"
    exit 1
fi
if [[ ! -e "${staging_dir}" ]]; then
    mkdir -- "${staging_dir}"
fi

remove_private_temporary() {
    local temporary="$1"

    if [[ ! -e "${temporary}" ]]; then
        return
    fi
    if [[ ! -f "${temporary}" || -L "${temporary}" ]]; then
        echo "An unsafe temporary entry exists in private save staging:"
        echo "${temporary}"
        exit 1
    fi
    rm -- "${temporary}"
}

remove_private_temporary "${stage_nav_yaml}.tmp"
remove_private_temporary "${stage_nav_image}.tmp"
remove_private_temporary "${stage_mount_config}.tmp"
remove_private_temporary "${stage_mapping_config}.tmp"
remove_private_temporary "${stage_metadata}.tmp"
remove_private_temporary "${stage_session_temporary}"
shopt -s nullglob
for resolver_temporary in "${staging_dir}"/.deployment.yaml.*.tmp; do
    remove_private_temporary "${resolver_temporary}"
done
shopt -u nullglob
if [[ ! -e "${stage_session}" ]]; then
    if ! (set -o noclobber; {
        printf 'schema_version: 1\n'
        printf 'map_name: "%s"\n' "${map_name}"
        printf 'profile_id: "%s"\n' "${active_profile_id}"
        printf 'profile_path: "%s"\n' "${profile_relative}"
        printf 'profile_output_dir: "%s"\n' "${active_output_dir}"
        printf 'mapping_started_at_utc: "%s"\n' "${mapping_started_at}"
    } >"${stage_session_temporary}"); then
        echo "Could not reserve the private save staging directory."
        exit 1
    fi
    python3 - "${stage_session_temporary}" <<'PY'
import os
from pathlib import Path
import sys

path = Path(sys.argv[1])
with path.open("rb") as stream:
    os.fsync(stream.fileno())
PY
    mv --no-clobber -- "${stage_session_temporary}" "${stage_session}"
fi
if [[ ! -s "${stage_session}" || -L "${stage_session}" ]]; then
    echo "The private save staging reservation is invalid."
    exit 1
fi
python3 - "${stage_session}" "${map_name}" "${active_profile_id}" \
    "${profile_relative}" "${active_output_dir}" "${mapping_started_at}" <<'PY'
from pathlib import Path
import sys
import yaml

try:
    value = yaml.safe_load(Path(sys.argv[1]).read_text(encoding="utf-8"))
except (OSError, UnicodeError, yaml.YAMLError) as error:
    raise SystemExit(f"Invalid save staging reservation: {error}")
expected = {
    "schema_version": 1,
    "map_name": sys.argv[2],
    "profile_id": sys.argv[3],
    "profile_path": sys.argv[4],
    "profile_output_dir": sys.argv[5],
    "mapping_started_at_utc": sys.argv[6],
}
if value != expected:
    raise SystemExit("Save staging reservation does not match the active mapping session")
PY

for artifact in \
    "${stage_map}" "${stage_cloud}" "${stage_nav_yaml}" \
    "${stage_nav_image}" "${stage_mount_config}" \
    "${stage_mapping_config}" "${stage_deployment}" "${stage_metadata}" \
    "${target_map}" "${target_cloud}" "${target_nav_yaml}" \
    "${target_nav_image}" "${target_mount_config}" \
    "${target_mapping_config}" "${target_deployment}" "${target_metadata}"; do
    if [[ -e "${artifact}" \
        && ( ! -f "${artifact}" || -L "${artifact}" || ! -s "${artifact}" ) ]]; then
        echo "A save artifact is not a nonempty regular file: ${artifact}"
        exit 1
    fi
done

if ! current_profile_json="$(
    "${docker_command[@]}" exec "${mapping_container_name}" bash -lc \
        'source /opt/ros/humble/setup.bash \
        && source /workspace/ros_ws/install/setup.bash \
        && ros2 run ultraviolet_odin1_nav deployment_profile.py \
            validate "$1" --mode mapping --format json' \
        bash "${profile_container}" 2>&1
)"; then
    echo "The deployment profile no longer passes mapping validation."
    echo "${current_profile_json}"
    exit 1
fi
if ! current_profile_output="$(
    CURRENT_PROFILE_JSON="${current_profile_json}" python3 - \
        "${active_profile_id}" \
        "${mapping_configuration_id}" \
        "${map_name}" \
        "${map_dir_container}" <<'PY'
import json
import os
import sys

try:
    profile = json.loads(os.environ["CURRENT_PROFILE_JSON"])
except (KeyError, json.JSONDecodeError) as error:
    raise SystemExit(f"Invalid current profile validation output: {error}")
expected = {
    "profile_id": sys.argv[1],
    "mapping_configuration_id": sys.argv[2],
    "map_name": sys.argv[3],
    "map_directory": sys.argv[4],
    "mode": "mapping",
    "bound": False,
}
for key, value in expected.items():
    if profile.get(key) != value:
        raise SystemExit(f"The deployment profile changed during mapping: {key}")
name = profile.get("profile_name")
if not isinstance(name, str) or not name:
    raise SystemExit("Invalid current profile validation output: profile_name")
print(name)
PY
)"; then
    exit 1
fi
profile_name="${current_profile_output}"

session_logs="$(
    "${docker_command[@]}" logs "${mapping_container_name}" 2>&1 || true
)"
if ! grep -q "Custom map mode: 1" <<<"${session_logs}"; then
    echo "The active container has not confirmed Odin1 mapping mode."
    exit 1
fi
if ! grep -q "Device ready and streams activated" <<<"${session_logs}"; then
    echo "The Odin1 driver is not ready. Wait for its ready message."
    exit 1
fi
copy_active_config() {
    local source="$1"
    local staged="$2"
    local final="$3"

    if [[ -s "${final}" ]]; then
        if ! cmp --silent -- "${source}" "${final}"; then
            echo "A finalized configuration differs from the active profile: ${final}"
            exit 1
        fi
        return
    fi
    if [[ ! -e "${staged}" ]]; then
        local temporary="${staged}.tmp"
        if [[ -e "${temporary}" ]]; then
            rm -- "${temporary}"
        fi
        cp --no-clobber -- "${source}" "${temporary}"
        if ! cmp --silent -- "${source}" "${temporary}"; then
            echo "A temporary configuration copy is incomplete: ${temporary}"
            exit 1
        fi
        mv --no-clobber -- "${temporary}" "${staged}"
    fi
    if ! cmp --silent -- "${source}" "${staged}"; then
        rm -- "${staged}"
        copy_active_config "${source}" "${staged}" "${final}"
    fi
}

finalize_artifact() {
    local staged="$1"
    local final="$2"

    if [[ -s "${final}" ]]; then
        if [[ -e "${staged}" ]] && ! cmp --silent -- "${staged}" "${final}"; then
            echo "A staged artifact differs from its finalized copy: ${final}"
            exit 1
        fi
        return
    fi
    if [[ ! -s "${staged}" ]]; then
        echo "A required staged artifact is missing or empty: ${staged}"
        exit 1
    fi
    mv --no-clobber -- "${staged}" "${final}"
    if [[ -e "${staged}" || ! -s "${final}" ]]; then
        echo "Could not atomically finalize map artifact: ${final}"
        exit 1
    fi
}

copy_active_config \
    "${mount_overlay_host}" "${stage_mount_config}" "${target_mount_config}"
copy_active_config \
    "${octomap_overlay_host}" "${stage_mapping_config}" \
    "${target_mapping_config}"

if [[ ! -s "${target_cloud}" && ! -s "${stage_cloud}" ]]; then
    echo "Saving the recorded map cloud..."
    if ! cloud_save_response="$(
        timeout "${cloud_save_timeout_seconds}" \
            "${docker_command[@]}" exec "${mapping_container_name}" bash -lc \
            'source /opt/ros/humble/setup.bash \
            && source /workspace/ros_ws/install/setup.bash \
            && ros2 service call /map_cloud_recorder/save \
                std_srvs/srv/Trigger "{}"' 2>&1
    )"; then
        echo "The map-cloud recorder did not complete within ${cloud_save_timeout_seconds} seconds."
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
    mv --no-clobber -- "${target_cloud}" "${stage_cloud}"
    if [[ -e "${target_cloud}" || ! -s "${stage_cloud}" ]]; then
        echo "Could not move the recorded cloud into private staging."
        exit 1
    fi
fi

validate_nav_pair() {
    local yaml_path="$1"
    local image_path="$2"

    python3 - "${yaml_path}" "${image_path}" "${octomap_overlay_host}" \
        "${free_threshold}" "${occupied_threshold}" <<'PY'
from pathlib import Path
import math
import sys
import yaml

yaml_path = Path(sys.argv[1])
image_path = Path(sys.argv[2])
try:
    metadata = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    overlay = yaml.safe_load(Path(sys.argv[3]).read_text(encoding="utf-8"))
    expected_resolution = float(
        overlay["octomap_server"]["ros__parameters"]["resolution"]
    )
except (OSError, UnicodeError, yaml.YAMLError, KeyError, TypeError, ValueError) as error:
    raise SystemExit(f"Invalid Nav2 map or active mapping overlay: {error}")
if not isinstance(metadata, dict) or set(metadata) != {
    "image", "mode", "resolution", "origin", "negate",
    "occupied_thresh", "free_thresh",
}:
    raise SystemExit("Invalid Nav2 map metadata fields")
if metadata["image"] != image_path.name or metadata["mode"] != "trinary":
    raise SystemExit("Invalid Nav2 map identity or mode")
if metadata["negate"] != 0 or isinstance(metadata["negate"], bool):
    raise SystemExit("Invalid Nav2 map negate value")
origin = metadata["origin"]
if not isinstance(origin, list) or len(origin) != 3:
    raise SystemExit("Invalid Nav2 map origin")
for key, expected in {
    "resolution": expected_resolution,
    "free_thresh": float(sys.argv[4]),
    "occupied_thresh": float(sys.argv[5]),
}.items():
    actual = metadata.get(key)
    if isinstance(actual, bool) or not isinstance(actual, (int, float)):
        raise SystemExit(f"Invalid Nav2 map {key}")
    if not math.isclose(float(actual), expected, rel_tol=0.0, abs_tol=1e-12):
        raise SystemExit(f"Nav2 map {key} does not match the profile")

data = image_path.read_bytes()
index = 0
whitespace = b" \t\r\n\v\f"
def token():
    global index
    while index < len(data):
        if data[index] in whitespace:
            index += 1
        elif data[index] == 35:
            while index < len(data) and data[index] not in b"\r\n":
                index += 1
        else:
            break
    start = index
    while index < len(data) and data[index] not in whitespace and data[index] != 35:
        index += 1
    if start == index:
        raise SystemExit("Incomplete Nav2 PGM header")
    return data[start:index]
try:
    magic = token()
    width, height, maximum = int(token()), int(token()), int(token())
except ValueError as error:
    raise SystemExit(f"Invalid Nav2 PGM header: {error}")
if magic != b"P5" or width <= 0 or height <= 0 or not 0 < maximum <= 255:
    raise SystemExit("Unsupported Nav2 PGM format")
if index >= len(data) or data[index] not in whitespace:
    raise SystemExit("Unterminated Nav2 PGM header")
index += 2 if data[index:index + 2] == b"\r\n" else 1
if len(data) - index != width * height:
    raise SystemExit("Nav2 PGM raster has the wrong size")
PY
}

nav_yaml_candidate="${stage_nav_yaml}"
nav_image_candidate="${stage_nav_image}"
[[ -s "${target_nav_yaml}" ]] && nav_yaml_candidate="${target_nav_yaml}"
[[ -s "${target_nav_image}" ]] && nav_image_candidate="${target_nav_image}"
if [[ -s "${nav_yaml_candidate}" && -s "${nav_image_candidate}" ]]; then
    if ! validate_nav_pair "${nav_yaml_candidate}" "${nav_image_candidate}"; then
        if [[ "${nav_yaml_candidate}" == "${stage_nav_yaml}" ]]; then
            rm -- "${stage_nav_yaml}"
        fi
        if [[ "${nav_image_candidate}" == "${stage_nav_image}" ]]; then
            rm -- "${stage_nav_image}"
        fi
        echo "Removed invalid session-owned staged Nav2 data. Retry the save command."
        exit 1
    fi
fi

if [[ ! -s "${nav_yaml_candidate}" || ! -s "${nav_image_candidate}" ]]; then
    if [[ -s "${target_nav_yaml}" || -s "${target_nav_image}" ]]; then
        echo "The finalized Nav2 map is incomplete and has no staged counterpart."
        exit 1
    fi
    rm -f -- "${stage_nav_yaml}" "${stage_nav_image}"
    echo "Creating the Nav2 occupancy map..."
    if ! occupancy_save_response="$(
        timeout "${occupancy_save_timeout_seconds}" \
            "${docker_command[@]}" exec "${mapping_container_name}" bash -lc \
            'source /opt/ros/humble/setup.bash \
            && source /workspace/ros_ws/install/setup.bash \
            && ros2 run nav2_map_server map_saver_cli \
                -t /mapping/occupancy \
                -f "$1/nav2_map" \
                --fmt pgm \
                --mode trinary \
                --free "$2" \
                --occ "$3"' \
            bash "${staging_dir_container}" "${free_threshold}" \
            "${occupied_threshold}" 2>&1
    )"; then
        echo "The live occupancy-map save failed."
        echo "${occupancy_save_response}"
        echo "The Odin map was not requested. Keep the mapping session open."
        exit 1
    fi
    echo "${occupancy_save_response}"
    if [[ ! -s "${stage_nav_image}" || ! -s "${stage_nav_yaml}" ]]; then
        echo "Map Saver reported success, but a staged Nav2 map file is missing."
        exit 1
    fi
    validate_nav_pair "${stage_nav_yaml}" "${stage_nav_image}"
fi

if [[ ! -s "${target_map}" && ! -s "${stage_map}" ]]; then
    if ! "${docker_command[@]}" exec "${mapping_container_name}" \
        test ! -e /tmp/odin_command.txt; then
        echo "The Odin1 driver already has a pending command. Wait and try again."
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
    if [[ ! -s "${raw_map_path}" || -L "${raw_map_path}" ]]; then
        echo "The driver reported success, but the map file is missing or invalid:"
        echo "${raw_map_path}"
        exit 1
    fi
    mv --no-clobber -- "${raw_map_path}" "${stage_map}"
    if [[ -e "${raw_map_path}" || ! -s "${stage_map}" ]]; then
        echo "Could not move the Odin map into private staging."
        exit 1
    fi
fi

finalize_artifact "${stage_map}" "${target_map}"
finalize_artifact "${stage_cloud}" "${target_cloud}"
finalize_artifact "${stage_nav_yaml}" "${target_nav_yaml}"
finalize_artifact "${stage_nav_image}" "${target_nav_image}"
finalize_artifact "${stage_mount_config}" "${target_mount_config}"
finalize_artifact "${stage_mapping_config}" "${target_mapping_config}"

for artifact in \
    "${target_map}" "${target_cloud}" "${target_nav_yaml}" \
    "${target_nav_image}" "${target_mount_config}" \
    "${target_mapping_config}"; do
    if [[ ! -s "${artifact}" || -L "${artifact}" ]]; then
        echo "A finalized map artifact is missing or invalid: ${artifact}"
        exit 1
    fi
done

target_deployment_container="${map_dir_container}/deployment.yaml"
if [[ ! -e "${target_deployment}" && ! -e "${stage_deployment}" ]]; then
    if ! seal_output="$(
        "${docker_command[@]}" exec "${mapping_container_name}" bash -lc \
            'source /opt/ros/humble/setup.bash \
            && source /workspace/ros_ws/install/setup.bash \
            && ros2 run ultraviolet_odin1_nav deployment_profile.py \
                seal "$1" --output "$2"' \
            bash "${profile_container}" "${stage_deployment_container}" 2>&1
    )"; then
        echo "The saved artifacts could not be sealed to the deployment profile."
        echo "${seal_output}"
        exit 1
    fi
fi
if [[ -e "${stage_deployment_lock}" ]]; then
    remove_private_temporary "${stage_deployment_lock}"
fi
if [[ -e "${target_deployment}" && -e "${stage_deployment}" ]] \
    && ! cmp --silent -- "${stage_deployment}" "${target_deployment}"; then
    echo "The staged deployment differs from its finalized copy."
    exit 1
fi
if [[ -s "${target_deployment}" ]]; then
    deployment_to_validate_container="${target_deployment_container}"
else
    deployment_to_validate_container="${stage_deployment_container}"
fi
if [[ ! -s "$(container_path_to_host "${deployment_to_validate_container}")" ]]; then
    echo "The profile resolver reported success but deployment.yaml is missing."
    exit 1
fi

if ! sealed_profile_json="$(
    "${docker_command[@]}" exec "${mapping_container_name}" bash -lc \
        'source /opt/ros/humble/setup.bash \
        && source /workspace/ros_ws/install/setup.bash \
        && ros2 run ultraviolet_odin1_nav deployment_profile.py \
            validate "$1" --mode localization --format json' \
        bash "${deployment_to_validate_container}" 2>&1
)"; then
    echo "The sealed deployment profile failed saved-mode validation."
    echo "${sealed_profile_json}"
    if [[ "${deployment_to_validate_container}" \
        == "${stage_deployment_container}" ]]; then
        rm -- "${stage_deployment}"
        echo "Removed invalid session-owned staged deployment. Retry the save command."
    fi
    exit 1
fi
if ! sealed_profile_id="$(
    SEALED_PROFILE_JSON="${sealed_profile_json}" python3 - \
        "${mapping_configuration_id}" "${map_name}" \
        "${active_profile_id}" <<'PY'
import json
import os
import re
import sys

try:
    profile = json.loads(os.environ["SEALED_PROFILE_JSON"])
except (KeyError, json.JSONDecodeError) as error:
    raise SystemExit(f"Invalid sealed profile validation output: {error}")
if profile.get("mapping_configuration_id") != sys.argv[1]:
    raise SystemExit("The sealed profile has a different mapping identity")
if profile.get("map_name") != sys.argv[2] or profile.get("bound") is not True:
    raise SystemExit("The sealed profile has a different map or is not bound")
if profile.get("unbound_profile_id") != sys.argv[3]:
    raise SystemExit("The sealed profile does not match the active unbound profile")
profile_id = profile.get("profile_id")
if not isinstance(profile_id, str) or not re.fullmatch(r"[0-9a-f]{64}", profile_id):
    raise SystemExit("The sealed profile has an invalid profile_id")
print(profile_id)
PY
)"; then
    exit 1
fi
finalize_artifact "${stage_deployment}" "${target_deployment}"

driver_revision="$(
    git -C "${repo_root}/ros_ws/src/odin_ros_driver" rev-parse HEAD \
        2>/dev/null || printf 'unknown'
)"
if [[ ! -e "${target_metadata}" && ! -e "${stage_metadata}" ]]; then
    saved_at_utc="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
    stage_metadata_temporary="${stage_metadata}.tmp"
    rm -f -- "${stage_metadata_temporary}"
    if ! (set -o noclobber; {
        printf 'schema_version: 1\n'
        printf 'map_name: "%s"\n' "${map_name}"
        printf 'mapping_started_at_utc: "%s"\n' "${mapping_started_at}"
        printf 'saved_at_utc: "%s"\n' "${saved_at_utc}"
        printf 'source_deployment_profile: "%s"\n' "${profile_relative}"
        printf 'source_profile_name: "%s"\n' "${profile_name}"
        printf 'mapping_profile_id: "%s"\n' "${active_profile_id}"
        printf 'sealed_profile_id: "%s"\n' "${sealed_profile_id}"
        printf 'mapping_configuration_id: "%s"\n' \
            "${mapping_configuration_id}"
        printf 'deployment_profile: "deployment.yaml"\n'
        printf 'odin_map: "odin_map.bin"\n'
        printf 'source_cloud: "source_cloud.pcd"\n'
        printf 'source_cloud_frame: "%s"\n' "${source_cloud_frame}"
        printf 'source_cloud_voxel_size_m: %s\n' "${recording_voxel_size}"
        printf 'nav2_map_yaml: "nav2_map.yaml"\n'
        printf 'nav2_map_image: "nav2_map.pgm"\n'
        printf 'nav2_map_frame: "map"\n'
        printf 'map_saver_free_threshold: %s\n' "${free_threshold}"
        printf 'map_saver_occupied_threshold: %s\n' "${occupied_threshold}"
        printf 'resolved_mount_config: "resolved_mount.yaml"\n'
        printf 'resolved_mapping_config: "resolved_mapping.yaml"\n'
        printf 'occupancy_mapping_source: "/mapping/cloud_filtered"\n'
        printf 'occupancy_mapping_backend: "calibrated_octomap_server"\n'
        printf 'odin_driver_revision: "%s"\n' "${driver_revision}"
        printf 'map_format: "manifold_odin1_bin"\n'
    } >"${stage_metadata_temporary}"); then
        echo "Could not write staged metadata: ${stage_metadata}"
        exit 1
    fi
    mv --no-clobber -- "${stage_metadata_temporary}" "${stage_metadata}"
fi

metadata_to_validate="${target_metadata}"
if [[ ! -s "${metadata_to_validate}" ]]; then
    metadata_to_validate="${stage_metadata}"
fi
if ! python3 - "${metadata_to_validate}" "${map_name}" "${mapping_started_at}" \
    "${profile_relative}" "${profile_name}" "${active_profile_id}" \
    "${sealed_profile_id}" "${mapping_configuration_id}" \
    "${source_cloud_frame}" "${recording_voxel_size}" "${free_threshold}" \
    "${occupied_threshold}" <<'PY'
from pathlib import Path
import math
import re
import sys
import yaml

try:
    value = yaml.safe_load(Path(sys.argv[1]).read_text(encoding="utf-8"))
except (OSError, UnicodeError, yaml.YAMLError) as error:
    raise SystemExit(f"Invalid saved map metadata: {error}")
expected = {
    "schema_version": 1,
    "map_name": sys.argv[2],
    "mapping_started_at_utc": sys.argv[3],
    "source_deployment_profile": sys.argv[4],
    "source_profile_name": sys.argv[5],
    "mapping_profile_id": sys.argv[6],
    "sealed_profile_id": sys.argv[7],
    "mapping_configuration_id": sys.argv[8],
    "deployment_profile": "deployment.yaml",
    "odin_map": "odin_map.bin",
    "source_cloud": "source_cloud.pcd",
    "source_cloud_frame": sys.argv[9],
    "nav2_map_yaml": "nav2_map.yaml",
    "nav2_map_image": "nav2_map.pgm",
    "nav2_map_frame": "map",
    "resolved_mount_config": "resolved_mount.yaml",
    "resolved_mapping_config": "resolved_mapping.yaml",
    "occupancy_mapping_source": "/mapping/cloud_filtered",
    "occupancy_mapping_backend": "calibrated_octomap_server",
    "map_format": "manifold_odin1_bin",
}
if not isinstance(value, dict) or set(value) != {
    *expected,
    "saved_at_utc",
    "source_cloud_voxel_size_m",
    "map_saver_free_threshold",
    "map_saver_occupied_threshold",
    "odin_driver_revision",
}:
    raise SystemExit("Saved map metadata has unexpected fields")
for key, expected_value in expected.items():
    if value.get(key) != expected_value:
        raise SystemExit(f"Saved map metadata does not match: {key}")
if not isinstance(value["saved_at_utc"], str) or not re.fullmatch(
    r"[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}Z",
    value["saved_at_utc"],
):
    raise SystemExit("Saved map metadata has an invalid saved_at_utc")
numeric = {
    "source_cloud_voxel_size_m": float(sys.argv[10]),
    "map_saver_free_threshold": float(sys.argv[11]),
    "map_saver_occupied_threshold": float(sys.argv[12]),
}
for key, expected_value in numeric.items():
    actual = value.get(key)
    if isinstance(actual, bool) or not isinstance(actual, (int, float)):
        raise SystemExit(f"Saved map metadata has an invalid {key}")
    if not math.isclose(float(actual), expected_value, rel_tol=0.0, abs_tol=1e-12):
        raise SystemExit(f"Saved map metadata does not match: {key}")
if not isinstance(value["odin_driver_revision"], str):
    raise SystemExit("Saved map metadata has an invalid odin_driver_revision")
PY
then
    if [[ "${metadata_to_validate}" == "${stage_metadata}" ]]; then
        rm -- "${stage_metadata}"
        echo "Removed invalid session-owned staged metadata. Retry the save command."
    fi
    exit 1
fi
finalize_artifact "${stage_metadata}" "${target_metadata}"

for staged in \
    "${stage_map}" "${stage_cloud}" "${stage_nav_yaml}" \
    "${stage_nav_image}" "${stage_mount_config}" \
    "${stage_mapping_config}" "${stage_deployment}" "${stage_metadata}"; do
    if [[ -e "${staged}" ]]; then
        rm -- "${staged}"
    fi
done
find "${staging_dir}" -maxdepth 1 -type f -name '*.tmp' -delete
rm -- "${stage_session}"
if ! rmdir -- "${staging_dir}"; then
    echo "The private save staging directory contains unexpected data:"
    echo "${staging_dir}"
    exit 1
fi

rm -- "${recording_marker}"

echo "Map transfer completed and deployment profile sealed."
echo "Odin map: ${target_map}"
echo "Map cloud: ${target_cloud}"
echo "Nav2 map: ${target_nav_yaml}"
echo "Deployment: ${target_deployment}"
echo "Metadata: ${target_metadata}"
echo "View it later with:"
echo "  ./scripts/run.sh view-map runtime/maps/${map_name}/deployment.yaml"
echo "You can now stop the mapping session with Ctrl+C."
