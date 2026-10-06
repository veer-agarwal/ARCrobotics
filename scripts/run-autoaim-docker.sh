#!/usr/bin/env bash
# Run the auto-aim simulation (ros_ws/src/sentry_autoaim_sim) in Docker, on any Linux machine with
# Docker. No ROS 2, Gazebo or ros_gz on the host: everything runs in the "autoaim" image, which is
# docker/Dockerfile.sim plus OpenCV.
#
#   ./scripts/run-autoaim-docker.sh image                    build or rebuild the image for this user
#   ./scripts/run-autoaim-docker.sh build                    build the workspace, CV_Detection included
#   ./scripts/run-autoaim-docker.sh run [--lite] [--control] [LAUNCH_ARGUMENTS...]
#        e.g. run gimbal_mode:=tracking trajectory:=strafe, or run headless:=true duration_s:=20
#        --control: one command, one terminal. The launch runs in the background with its output in a
#        log file under ~/sentry_autoaim_runs/logs, and the interactive controller takes this terminal
#        (TAB actor, WASD/QE drive, P pause, M manual, 1-5 trajectory, H help). Ctrl-C or ESC stops
#        both. Without it the launch keeps the terminal, exactly as before.
#   ./scripts/run-autoaim-docker.sh sweep KEY V1 V2 ... -- [LAUNCH_ARGUMENTS...]
#   ./scripts/run-autoaim-docker.sh control                  ONE interactive controller: drive the
#        Sentry and the target and switch the target's automatic trajectories from one terminal
#        (TAB actor, P pause, M manual, 1-5 trajectory, H help, ESC quit)
#   ./scripts/run-autoaim-docker.sh drive [--legacy]         second terminal, during a tracking run
#   ./scripts/run-autoaim-docker.sh drive-target [--legacy]  second terminal, trajectory:=keyboard run
#   ./scripts/run-autoaim-docker.sh shell                    a shell in the running container
#   ./scripts/run-autoaim-docker.sh down                     stop the container
#
# Every command runs scripts/run-autoaim.sh inside the container, unchanged, so this path and the
# native one (that script on a host with ROS 2 Humble) take the same arguments and behave the same.
#
# CV_Detection (branch gazebo-sim-CV) is expected next to this repository, or at CV_DETECTION_DIR. It
# is bind-mounted read-only; nothing is copied into the image.
# The workspace builds into ros_ws/docker_autoaim, never the native ros_ws/build, install and log.
# Results stay on the host in ~/sentry_autoaim_runs (AUTOAIM_RESULTS_DIR).
# GPU access is detected and optional (scripts/lib/targets.sh, D2); without it Gazebo renders in
# software, which is slower but works. Runs on ROS domain 42 (ODIN1_SIM_ROS_DOMAIN_ID).

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/targets.sh
source "${repo_root}/scripts/lib/targets.sh"
# shellcheck source=lib/display.sh
source "${repo_root}/scripts/lib/display.sh"

usage() { sed -n '2,32p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

cv_branch_expected=gazebo-sim-CV
container_name=ultraviolet-sentry-autoaim
image_tag=robomaster-nav:humble-sim-autoaim
build_root="${repo_root}/ros_ws/docker_autoaim"

if [[ $# -lt 1 ]]; then
    usage
    exit 2
fi
command_name="$1"
shift
case "${command_name}" in
    -h|--help) usage; exit 0 ;;
esac

targets_load
targets_detect_platform

# ---- docker: the command to use, with the sudo fallback ------------------------------------------
docker_command=(docker)
setup_docker() {
    if ! command -v docker >/dev/null 2>&1; then
        echo "Docker is not installed. See docs/simulation/BOOTSTRAP.md (Install Docker)." >&2
        exit 1
    fi
    # The Compose plugin is a CLI plugin, so check it before any sudo decision, which needs the daemon.
    if ! docker compose version >/dev/null 2>&1; then
        echo "The Docker Compose plugin is missing (sudo apt install docker-compose-plugin)." >&2
        exit 1
    fi
    if ! docker info >/dev/null 2>&1; then
        echo "Using sudo for Docker. To avoid it: sudo usermod -aG docker \"\$USER\", then log in again."
        # sudo resets the environment, and the compose file reads these.
        local preserved="AUTOAIM_CV_DIR,AUTOAIM_RESULTS_DIR,ODIN1_SIM_UID,ODIN1_SIM_GID"
        preserved+=",ODIN1_SIM_ROS_DOMAIN_ID,HOME,DISPLAY,WAYLAND_DISPLAY,GAZEBO_LITE"
        preserved+=",$(grep -oE '^[A-Z0-9_]+' "${targets_file}" | paste -sd, -)"
        docker_command=(sudo "--preserve-env=${preserved}" docker)
    fi
}

# ---- CV_Detection, the host paths the compose file reads, and the GPU override --------------------
compose_files=()
setup_compose() {
    local cv_dir="${CV_DETECTION_DIR:-${repo_root}/../CV_Detection}"
    if [[ ! -f "${cv_dir}/yolo_cpp/package.xml" ]]; then
        echo "CV_Detection not found at ${cv_dir}. Clone it (branch ${cv_branch_expected}) next to" >&2
        echo "this repository or set CV_DETECTION_DIR:" >&2
        echo "  git clone --branch ${cv_branch_expected} <CV_Detection> $(dirname -- "${repo_root}")/CV_Detection" >&2
        exit 1
    fi
    # An absolute path: Docker rejects a relative bind mount, and a relative CV_DETECTION_DIR would
    # otherwise be read against the compose file's directory instead of the caller's.
    AUTOAIM_CV_DIR="$(cd -- "${cv_dir}" && pwd)"
    local cv_branch
    cv_branch="$(git -C "${AUTOAIM_CV_DIR}" rev-parse --abbrev-ref HEAD 2>/dev/null || echo '?')"
    echo "CV_Detection: ${AUTOAIM_CV_DIR} (${cv_branch})"
    if [[ "${cv_branch}" != "${cv_branch_expected}" ]]; then
        targets_warn "CV_Detection is on branch '${cv_branch}', not ${cv_branch_expected}, which is the" \
            "branch the auto-aim simulation tests (aim_params.yaml, the tracker and solver parameters)." \
            "Switch with: git -C ${AUTOAIM_CV_DIR} switch ${cv_branch_expected}"
    fi
    # The bind-mounted directories must exist and belong to this user before compose runs: Docker
    # would otherwise create them as root, and the container user could not write to them.
    AUTOAIM_RESULTS_DIR="${AUTOAIM_RESULTS_DIR:-${HOME}/sentry_autoaim_runs}"
    mkdir -p "${AUTOAIM_RESULTS_DIR}" "${build_root}/build" "${build_root}/install" "${build_root}/log"
    ODIN1_SIM_UID="$(id -u)"
    ODIN1_SIM_GID="$(id -g)"
    export AUTOAIM_CV_DIR AUTOAIM_RESULTS_DIR ODIN1_SIM_UID ODIN1_SIM_GID
    export ODIN1_SIM_ROS_DOMAIN_ID="${ODIN1_SIM_ROS_DOMAIN_ID:-42}"

    targets_detect_gpu_mode "${docker_command[@]}"
    compose_files=(-f "${repo_root}/compose.sim.yaml")
    if [[ -n "${SIM_GPU_COMPOSE_FILE}" ]]; then
        compose_files+=(-f "${SIM_GPU_COMPOSE_FILE}")
    fi
    echo "Platform: ${HOST_KIND} ${HOST_ARCH}, Ubuntu ${HOST_UBUNTU:-?}, GPU access: ${SIM_GPU_MODE}"
    if [[ "${SIM_GPU_MODE}" == none ]]; then
        targets_warn "No NVIDIA container runtime, CDI spec or WSL GPU found. Gazebo will render in" \
            "software: the simulation runs, with a lower real-time factor."
    fi
}

compose() {
    "${docker_command[@]}" compose "${compose_files[@]}" "$@"
}

require_image() {
    if ! "${docker_command[@]}" image inspect "${image_tag}" >/dev/null 2>&1; then
        echo "Building ${image_tag} (first run; a few minutes) ..."
        compose build autoaim
    fi
}

# Mirrors run-sim.sh: a clear message instead of "package not found" from ros2 launch.
require_workspace() {
    if [[ ! -f "${build_root}/install/setup.bash" ]]; then
        echo "The container workspace is not built. Run: ./scripts/run-autoaim-docker.sh build" >&2
        exit 1
    fi
}

require_running() {
    if [[ -z "$("${docker_command[@]}" ps --quiet --filter "name=^${container_name}$")" ]]; then
        echo "No auto-aim simulation container is running." >&2
        echo "Start one first: ./scripts/run-autoaim-docker.sh run gimbal_mode:=tracking" >&2
        exit 1
    fi
}

# ---- the X11 socket and an xhost grant, only for a command that opens windows ---------------------
display_added=0
cleanup() {
    if [[ "${display_added}" -eq 1 ]]; then
        xhost -SI:localuser:"$(id -un)" >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT

display_arguments=()
add_display() {
    if [[ -z "${DISPLAY:-}" ]]; then
        echo "No DISPLAY for the Gazebo and RViz windows." >&2
        echo "Use a headless run: ./scripts/run-autoaim-docker.sh run headless:=true duration_s:=20" >&2
        exit 1
    fi
    if ! display_access_open; then
        if ! command -v xhost >/dev/null 2>&1; then
            echo "The host xhost command is required for the Gazebo and RViz windows." >&2
            exit 1
        fi
        xhost "+SI:localuser:$(id -un)" >/dev/null
        display_added=1
    fi
    display_arguments=(--env "DISPLAY=${DISPLAY}" --volume /tmp/.X11-unix:/tmp/.X11-unix:rw)
}

# run_in_container COMMAND [ARGUMENTS...]: scripts/run-autoaim.sh in a new container.
run_in_container() {
    local extra=()
    [[ -n "${GAZEBO_LITE:-}" ]] && extra=(--env "GAZEBO_LITE=${GAZEBO_LITE}")
    # A container left behind by a hard-killed run would take the name.
    "${docker_command[@]}" rm --force "${container_name}" >/dev/null 2>&1 || true
    compose run --rm --name "${container_name}" "${display_arguments[@]}" "${extra[@]}" \
        autoaim ./scripts/run-autoaim.sh "$@"
}

# exec_in_container COMMAND [ARGUMENTS...]: the same script in the running container.
exec_in_container() {
    require_running
    exec "${docker_command[@]}" exec -it "${container_name}" ./scripts/run-autoaim.sh "$@"
}

case "${command_name}" in
    image)
        setup_docker
        setup_compose
        compose build autoaim
        ;;
    build)
        setup_docker
        setup_compose
        require_image
        run_in_container build
        ;;
    run)
        setup_docker
        setup_compose
        require_workspace
        require_image
        # Windows unless the run is headless; --lite still opens the Gazebo GUI.
        headless=false
        for argument in "$@"; do
            [[ "${argument}" == "headless:=true" ]] && headless=true
        done
        [[ "${headless}" == false ]] && add_display
        run_in_container run "$@"
        ;;
    sweep)
        # Every sweep run is headless (run-autoaim.sh passes headless:=true), so no display is needed.
        setup_docker
        setup_compose
        require_workspace
        require_image
        run_in_container sweep "$@"
        ;;
    control)
        setup_docker
        exec_in_container control "$@"
        ;;
    drive)
        setup_docker
        exec_in_container drive "$@"
        ;;
    drive-target)
        setup_docker
        exec_in_container drive-target "$@"
        ;;
    shell)
        setup_docker
        require_running
        exec "${docker_command[@]}" exec -it "${container_name}" bash
        ;;
    down)
        setup_docker
        "${docker_command[@]}" rm --force "${container_name}" >/dev/null 2>&1 || true
        echo "Stopped ${container_name}."
        ;;
    *) usage; exit 2 ;;
esac
