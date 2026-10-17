#!/usr/bin/env bash
# One command from a fresh clone to a running, verified simulation.
#
#   ./bootstrap.sh jetson            # Jetson (e.g. Orin Nano): headless gz sim -s in the prebuilt image
#   ./bootstrap.sh desktop           # PC: Gazebo GUI + RViz in the prebuilt image
#   ./bootstrap.sh desktop --native  # PC with ROS 2 Humble + Gazebo Harmonic installed: no Docker
#
# Options:
#   --build      build the image locally instead of pulling SIM_IMAGE@SIM_IMAGE_DIGEST
#   --no-smoke   start the simulation without running scripts/smoke_test.sh
#   --down       stop the simulation started by this script
#   -h, --help   this help
#
# Environment:
#   SIM_LAUNCH_ARGS   extra sim.launch.py arguments, e.g. "physics_step:=0.002 start:=blue"
#   SMOKE_MIN_RTF     real-time factor the smoke test requires (default 0.8)
#   SIM_DDS_PEERS     "IP [IP...]" of other machines for split-host runs (scripts/dds_peers.sh)
#
# Versions, base image, image digest and arena come from config/targets.env.
# Jetson support is designed but not yet verified on hardware: see
# docs/simulation/BOOTSTRAP.md.

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=scripts/lib/targets.sh
source "${repo_root}/scripts/lib/targets.sh"

usage() { sed -n '2,21p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

profile=""
native=0
build=0
smoke=1
down=0
while [[ $# -gt 0 ]]; do
    case "$1" in
        desktop|jetson) profile="$1" ;;
        --native) native=1 ;;
        --build) build=1 ;;
        --no-smoke) smoke=0 ;;
        --down) down=1 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "Unknown argument: $1" >&2; usage; exit 2 ;;
    esac
    shift
done
if [[ -z "${profile}" ]]; then
    usage
    exit 2
fi

started_at=${SECONDS}
targets_load
targets_detect_platform
targets_print_summary
targets_check_jetson_matches
targets_explain_host_os

ODIN1_SIM_UID="$(id -u)"
ODIN1_SIM_GID="$(id -g)"
export ODIN1_SIM_UID ODIN1_SIM_GID
export ODIN1_SIM_ROS_DOMAIN_ID="${ODIN1_SIM_ROS_DOMAIN_ID:-42}"
export SIM_LAUNCH_ARGS="${SIM_LAUNCH_ARGS:-}"
native_state_dir="${XDG_STATE_HOME:-${HOME}/.local/state}/sentry_sim"

# Split-host runs: unicast DDS discovery of the listed machines.
SIM_DDS_PROFILE=""
if [[ -n "${SIM_DDS_PEERS:-}" && "${down}" -eq 0 ]]; then
    read -r -a dds_peers <<<"${SIM_DDS_PEERS}"
    "${repo_root}/scripts/dds_peers.sh" "${dds_peers[@]}" >/dev/null
    SIM_DDS_PROFILE="${native_state_dir}/fastdds_peers.xml"
    echo "DDS: unicast discovery of ${SIM_DDS_PEERS} (${SIM_DDS_PROFILE})"
fi
export SIM_DDS_PROFILE

# ---- native: ROS 2 and Gazebo installed on this host ---------------------------------------
if [[ "${native}" -eq 1 ]]; then
    pid_file="${native_state_dir}/native_sim.pid"
    if [[ "${down}" -eq 1 ]]; then
        if [[ -f "${pid_file}" ]] && kill -0 "$(cat "${pid_file}")" 2>/dev/null; then
            kill -INT -- "-$(cat "${pid_file}")" 2>/dev/null || kill -INT "$(cat "${pid_file}")"
            echo "Stopped the native simulation."
        else
            echo "No native simulation started by bootstrap.sh is running."
        fi
        rm -f "${pid_file}"
        exit 0
    fi
    if [[ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
        echo "ROS 2 ${ROS_DISTRO} is not installed. Install it, or drop --native to use Docker." >&2
        exit 1
    fi
    # ROS setup scripts read unset variables, so relax nounset while sourcing them.
    set +u
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
    set -u
    for requirement in gz xacro; do
        command -v "${requirement}" >/dev/null 2>&1 || {
            echo "Missing ${requirement}. See ros_ws/src/sentry_sim/README.md for the native packages." >&2
            exit 1
        }
    done
    ros2 pkg prefix ros_gz_sim >/dev/null 2>&1 || {
        echo "Missing ros_gz for Gazebo ${GZ_VERSION} (ros-${ROS_DISTRO}-ros-gz${GZ_VERSION})." >&2
        exit 1
    }
    echo "Building sentry_sim in ros_ws ..."
    (cd "${repo_root}/ros_ws" && colcon build --packages-select sentry_sim --symlink-install)
    set +u
    # shellcheck disable=SC1091
    source "${repo_root}/ros_ws/install/setup.bash"
    set -u
    mkdir -p "${native_state_dir}"
    log_file="${native_state_dir}/native_sim.log"
    launch_args=()
    [[ "${profile}" == jetson ]] && launch_args=(headless:=true rviz:=false)
    read -r -a extra_args <<<"${SIM_LAUNCH_ARGS}"
    if [[ -n "${SIM_DDS_PROFILE}" ]]; then
        export FASTRTPS_DEFAULT_PROFILES_FILE="${SIM_DDS_PROFILE}"
    fi
    echo "Starting the simulation (log: ${log_file}) ..."
    ROS_DOMAIN_ID="${ODIN1_SIM_ROS_DOMAIN_ID}" setsid ros2 launch sentry_sim sim.launch.py \
        "${launch_args[@]}" "${extra_args[@]}" >"${log_file}" 2>&1 &
    echo $! >"${pid_file}"
    if [[ "${smoke}" -eq 1 ]]; then
        ROS_DOMAIN_ID="${ODIN1_SIM_ROS_DOMAIN_ID}" "${repo_root}/scripts/smoke_test.sh" --native \
            || { echo "Smoke test failed. Simulation log: ${log_file}"; exit 1; }
    fi
    echo "Simulation running (ROS_DOMAIN_ID=${ODIN1_SIM_ROS_DOMAIN_ID}). Stop: ./bootstrap.sh ${profile} --native --down"
    echo "Done in $((SECONDS - started_at)) s."
    exit 0
fi

# ---- Docker ------------------------------------------------------------------------------------
if ! command -v docker >/dev/null 2>&1; then
    echo "Docker is not installed. See docs/simulation/BOOTSTRAP.md (Install Docker)." >&2
    exit 1
fi
preserved="ODIN1_SIM_UID,ODIN1_SIM_GID,ODIN1_SIM_ROS_DOMAIN_ID,SIM_LAUNCH_ARGS,SIM_IMAGE_REF,SIM_DDS_PROFILE"
preserved+=",DISPLAY,WAYLAND_DISPLAY"
preserved+=",$(grep -oE '^[A-Z0-9_]+' "${targets_file}" | paste -sd, -)"
docker_command=(docker)
if ! docker info >/dev/null 2>&1; then
    echo "Using sudo for Docker. To avoid it: sudo usermod -aG docker \"\$USER\", then log in again."
    docker_command=(sudo "--preserve-env=${preserved}" docker)
fi
if ! "${docker_command[@]}" compose version >/dev/null 2>&1; then
    echo "The Docker Compose plugin is missing (sudo apt install docker-compose-plugin)." >&2
    exit 1
fi

targets_detect_gpu_mode "${docker_command[@]}"
compose_files=(-f "${repo_root}/compose.sim.yaml")
if [[ -n "${SIM_GPU_COMPOSE_FILE}" ]]; then
    compose_files+=(-f "${SIM_GPU_COMPOSE_FILE}")
fi
if [[ -n "${SIM_DDS_PROFILE}" ]]; then
    compose_files+=(-f "${repo_root}/docker/compose.sim.dds-peers.yaml")
fi
echo "GPU access: ${SIM_GPU_MODE}"
if [[ "${SIM_GPU_MODE}" == none ]]; then
    targets_warn "No NVIDIA container runtime, CDI spec or WSL GPU found. The GPU lidar will render" \
        "in software or not at all. Install the NVIDIA Container Toolkit (docs/simulation/BOOTSTRAP.md)."
fi

compose() {
    "${docker_command[@]}" compose "${compose_files[@]}" --profile "${profile}" "$@"
}
service="sim-${profile}"
container="ultraviolet-sentry-sim-${profile}"

if [[ "${down}" -eq 1 ]]; then
    compose stop "${service}" >/dev/null 2>&1 || true
    compose rm --force "${service}" >/dev/null 2>&1 || true
    echo "Stopped ${container}."
    exit 0
fi

# Jetson-only checks: power mode and the robot's own vision stack.
if [[ "${HOST_KIND}" == jetson ]]; then
    if command -v nvpmodel >/dev/null 2>&1; then
        power_mode="$(nvpmodel -q 2>/dev/null | head -n 1 || true)"
        echo "Jetson power mode: ${power_mode:-unknown}"
        if [[ "${power_mode}" != *MAXN* ]]; then
            echo "  For the best real-time factor: sudo nvpmodel -m 0 && sudo jetson_clocks"
        fi
    fi
    if systemctl is-active --quiet stm-stack.service 2>/dev/null; then
        echo "Note: stm-stack.service (robot vision) is running. The simulation uses ROS_DOMAIN_ID" \
            "${ODIN1_SIM_ROS_DOMAIN_ID}, so the two do not exchange topics, but they share the CPU and GPU."
    fi
fi

# ---- image: pull the pinned digest, or build locally ---------------------------------------------
SIM_IMAGE_REF="$(targets_sim_image_ref)"
export SIM_IMAGE_REF
if [[ "${build}" -eq 1 ]] || ! targets_is_known "${SIM_IMAGE_DIGEST}"; then
    SIM_IMAGE_REF="robomaster-nav:humble-sim-runtime"
    export SIM_IMAGE_REF
    if [[ "${build}" -eq 0 ]]; then
        echo "SIM_IMAGE_DIGEST is UNKNOWN in config/targets.env, so the image is built locally."
    fi
    if [[ "${HOST_ARCH}" == arm64 ]]; then
        echo "  On arm64 this compiles ros_gz from source; expect 30+ minutes on an Orin Nano."
        echo "  Publishing the image once (scripts/build_image.sh --push) makes later runs a pull."
    fi
    "${repo_root}/scripts/build_image.sh" --load
elif ! "${docker_command[@]}" image inspect "${SIM_IMAGE_REF}" >/dev/null 2>&1; then
    echo "Pulling ${SIM_IMAGE_REF} ..."
    if ! "${docker_command[@]}" pull "${SIM_IMAGE_REF}"; then
        echo "Pull failed. Log in first (docs/simulation/BOOTSTRAP.md, Registry), or use --build." >&2
        exit 1
    fi
fi
echo "Image: ${SIM_IMAGE_REF}"

# ---- start ---------------------------------------------------------------------------------------
if [[ "${profile}" == desktop ]]; then
    if [[ -z "${DISPLAY:-}" ]]; then
        echo "No DISPLAY for the Gazebo and RViz windows. Use ./bootstrap.sh jetson for a headless run." >&2
        exit 1
    fi
    # shellcheck source=scripts/lib/display.sh
    source "${repo_root}/scripts/lib/display.sh"
    if ! display_access_open && command -v xhost >/dev/null 2>&1; then
        xhost "+SI:localuser:$(id -un)" >/dev/null || true
    fi
fi
"${docker_command[@]}" rm --force "${container}" >/dev/null 2>&1 || true
compose up --detach "${service}"
echo "Started ${container} (ROS_DOMAIN_ID=${ODIN1_SIM_ROS_DOMAIN_ID}, arena ${ARENA_VARIANT})."

if [[ "${smoke}" -eq 1 ]]; then
    if ! "${repo_root}/scripts/smoke_test.sh" --container "${container}"; then
        echo "Smoke test failed. Last simulation output:"
        "${docker_command[@]}" logs --tail 40 "${container}" || true
        exit 1
    fi
fi

cat <<EOF
Simulation running in ${container}. Done in $((SECONDS - started_at)) s.
  Logs:        docker logs -f ${container}
  Smoke test:  ./scripts/smoke_test.sh
  ROS 2 here:  export ROS_DOMAIN_ID=${ODIN1_SIM_ROS_DOMAIN_ID}
  Stop:        ./bootstrap.sh ${profile} --down
EOF
