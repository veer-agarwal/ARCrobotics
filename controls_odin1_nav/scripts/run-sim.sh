#!/usr/bin/env bash

set -euo pipefail

usage() {
    cat <<'EOF'
Usage:
  ./scripts/run-sim.sh image
  ./scripts/run-sim.sh build
  ./scripts/run-sim.sh test
  ./scripts/run-sim.sh sim [--lite] [LAUNCH_ARGUMENTS...]
  ./scripts/run-sim.sh combined [--lite] [LAUNCH_ARGUMENTS...]
  ./scripts/run-sim.sh teleop
  ./scripts/run-sim.sh drive [--legacy]
  ./scripts/run-sim.sh control
  ./scripts/run-sim.sh pitch RADIANS
  ./scripts/run-sim.sh check [CHECK_ARGUMENTS...]
  ./scripts/run-sim.sh check-interfaces [--mode any|forward|sideways|turn|stopped]
  ./scripts/run-sim.sh shell

Commands:
  image   Build or rebuild the sim image for the current host user
  build   Build the sentry_sim package in the Gazebo Harmonic sim image
          (creates the image first if it does not exist)
  test    Run the Odin1 mount, model, and Part 2 interface tests
  sim     Start ros2 launch sentry_sim sim.launch.py with the given arguments,
          for example: world:=test_arena start:=custom x:=0 y:=0
          --lite (or GAZEBO_LITE=1): lighter rendering for WSL2/WSLg (lite:=true:
          no shadows, no RViz, no robot camera; physics and sensor rates unchanged)
  combined  The nav sim and the auto-aim sim in one launch, in the same container name, so drive,
          check, check-interfaces, shell and smoke_test.sh work on it as on "sim":
          ros2 launch sentry_autoaim_sim combined_sim.launch.py (one world, one Sentry, one Gazebo
          partition; gimbal_mode:=tracking by default, gimbal_mode:=fixed for the fixed camera).
          It needs CV_Detection, which the sim image cannot build, so it runs in the auto-aim image
          and workspace. Once: ./scripts/run-autoaim-docker.sh image && ./scripts/run-autoaim-docker.sh build
          (CV_Detection next to this repository, or CV_DETECTION_DIR)
  teleop  Drive the running Sentry from the keyboard (see sentry_sim README)
  drive   Drive the running Sentry: W/S A/D Q/E (drive_teleop.py on /cmd_vel); C toggles the
          chase camera. --legacy uses teleop_twist_keyboard instead
  control The one controller for a running "combined" sim: W/A/S/D + Q/E the Sentry and I/J/K/L + U/O
          robot 2 at the same time, the arrow keys spin robot 2, P/M/1-5/R its modes, H help
          (sentry_autoaim_sim autoaim_control.py)
  pitch   Command the gimbal pitch in radians (positive is nose down)
  check   Check the live Odin1 cloud (see check_odin1_cloud.py --help)
  check-interfaces  Passively validate Part 2 cloud and odometry
  shell   Open a shell in the running simulation container

Use "sim headless:=true" without a desktop, for example over SSH on the AGX.
The simulation opens no USB device and uses ROS_DOMAIN_ID 42 by default
(ODIN1_SIM_ROS_DOMAIN_ID) so it stays separate from hardware modes.
EOF
}

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
# Base image, ros_gz release and arena come from config/targets.env.
# shellcheck source=lib/targets.sh
source "${repo_root}/scripts/lib/targets.sh"
# shellcheck source=lib/display.sh
source "${repo_root}/scripts/lib/display.sh"
targets_load
compose_files=(-f "${repo_root}/compose.yaml" -f "${repo_root}/compose.sim.yaml")
# On WSL2 the nvidia runtime gives CUDA but not OpenGL; without the d3d12 mounts the GPU lidar and the
# windows render in software (real-time factor ~0.3). Linux and Jetson keep the runtime from compose.sim.yaml.
targets_detect_platform
if [[ "${HOST_KIND}" == wsl && -e /dev/dxg ]]; then
    compose_files+=(-f "${repo_root}/docker/compose.sim.gpu-wsl.yaml")
fi
container_name="ultraviolet-sentry-sim"
# /opt/ros_gz exists only in the arm64 image, where ros_gz is built from source.
ros_setup="source /opt/ros/humble/setup.bash \
    && if [[ -f /opt/ros_gz/install/setup.bash ]]; then source /opt/ros_gz/install/setup.bash; fi"
# The container builds into its own build_docker / install_docker / log_docker, so it never touches
# the native ros_ws/build, install and log (run-autoaim.sh, bootstrap.sh --native): CMake caches
# record absolute paths, which differ between the host and /workspace.
docker_build="colcon --log-base log_docker build --build-base build_docker --install-base install_docker"
docker_install=/workspace/ros_ws/install_docker
workspace_setup="${ros_setup} \
    && if [[ ! -f ${docker_install}/setup.bash ]]; then \
        echo 'The container workspace is not built. Run: ./scripts/run-sim.sh build'; exit 1; fi \
    && source ${docker_install}/setup.bash"
# An image built before ADR 0031 has Gazebo Fortress, which cannot load the
# sentry_sim Harmonic world and hangs without an error.
require_harmonic="if ! command -v gz >/dev/null 2>&1; then \
    echo 'The sim image does not have Gazebo Harmonic. Rebuild it on the host:'; \
    echo './scripts/run-sim.sh image'; \
    exit 1; fi"
display_access_added=0
host_user="$(id -un)"

cleanup() {
    if [[ "${display_access_added}" -eq 1 ]]; then
        xhost -SI:localuser:"${host_user}" >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT

if ! command -v docker >/dev/null 2>&1; then
    echo "Docker is not installed or is not available on PATH."
    exit 1
fi
# compose.sim.yaml builds the image user with these IDs. env passes them
# through sudo, which would otherwise reset the environment.
sim_user_ids=("ODIN1_SIM_UID=$(id -u)" "ODIN1_SIM_GID=$(id -g)"
    "SIM_BASE_IMAGE=${SIM_BASE_IMAGE}" "ROS_GZ_VERSION=${ROS_GZ_VERSION}")
docker_command=(env "${sim_user_ids[@]}" docker)
if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo env "${sim_user_ids[@]}" docker)
fi

compose() {
    "${docker_command[@]}" compose "${compose_files[@]}" "$@"
}

require_running_sim() {
    if [[ -z "$("${docker_command[@]}" ps --quiet --filter "name=^${container_name}$")" ]]; then
        echo "The simulation is not running. Start ./scripts/run-sim.sh sim first."
        exit 1
    fi
}

# parse_launch_arguments PATTERN ARGUMENTS...: NAME:=VALUE launch arguments into launch_arguments, --lite
# into lite:=true, and headless=true when headless:=true is among them.
parse_launch_arguments() {
    local pattern="$1" argument
    shift
    headless=false
    launch_arguments=()
    for argument in "$@"; do
        if [[ "${argument}" == --lite ]]; then
            launch_arguments+=(lite:=true)
            continue
        fi
        if [[ ! "${argument}" =~ ${pattern} ]]; then
            echo "Unsupported launch argument: ${argument}"
            echo "Use NAME:=VALUE, for example world:=test_arena."
            exit 2
        fi
        if [[ "${argument}" == "headless:=true" ]]; then
            headless=true
        fi
        launch_arguments+=("${argument}")
    done
    if [[ "${GAZEBO_LITE:-}" == 1 && ! " ${launch_arguments[*]} " == *" lite:="* ]]; then
        launch_arguments+=(lite:=true)
    fi
}

add_display_access() {
    if [[ -z "${DISPLAY:-}" ]]; then
        echo "No graphical DISPLAY is available."
        echo "Use: ./scripts/run-sim.sh sim headless:=true"
        exit 1
    fi
    if display_access_open; then
        return
    fi
    if ! command -v xhost >/dev/null 2>&1; then
        echo "The host xhost command is required for Gazebo and RViz windows."
        exit 1
    fi
    xhost +SI:localuser:"${host_user}" >/dev/null
    display_access_added=1
}

if [[ $# -lt 1 ]]; then
    usage
    exit 2
fi
command_name="$1"
shift

case "${command_name}" in
    image)
        compose build sim
        ;;
    build)
        compose run --rm sim bash -lc \
            "${require_harmonic} \
            && cd /workspace/ros_ws \
            && ${ros_setup} \
            && ${docker_build} --packages-select sentry_sim --symlink-install"
        ;;
    test)
        compose run --rm sim bash -lc \
            "${require_harmonic} \
            && cd /workspace/ros_ws/src/sentry_sim \
            && ${ros_setup} \
            && python3 -m pytest -q -p no:cacheprovider test/test_odin1_mount.py \
            && python3 test/check_model.py \
            && python3 -m unittest discover -s test -p test_part2_interfaces.py"
        ;;
    sim)
        # The arguments are pasted into a bash -lc string, so values are kept to a shell-safe set.
        parse_launch_arguments '^[A-Za-z_]+:=[A-Za-z0-9_.+-]+$' "$@"

        run_arguments=(run --rm --name "${container_name}" --env "ARENA_VARIANT=${ARENA_VARIANT}")
        if [[ "${headless}" == false ]]; then
            add_display_access
            run_arguments+=(
                --env "DISPLAY=${DISPLAY}"
                --volume "/tmp/.X11-unix:/tmp/.X11-unix:rw"
            )
        fi
        compose "${run_arguments[@]}" sim bash -lc \
            "${require_harmonic} && ${workspace_setup} && ros2 launch sentry_sim sim.launch.py ${launch_arguments[*]}"
        ;;
    combined)
        # The arguments reach ros2 launch as separate words (no shell string), so values may also hold
        # / : , = and ~ (log_dir:=..., aim_set:=NODE.PARAM=VALUE); never whitespace.
        parse_launch_arguments '^[A-Za-z_][A-Za-z0-9_]*:=[A-Za-z0-9_.+/:,=~-]*$' "$@"
        autoaim_image=robomaster-nav:humble-sim-autoaim
        autoaim_install="${repo_root}/ros_ws/docker_autoaim/install"
        if ! "${docker_command[@]}" image inspect "${autoaim_image}" >/dev/null 2>&1; then
            echo "The auto-aim image ${autoaim_image} is missing. Build it: ./scripts/run-autoaim-docker.sh image"
            exit 1
        fi
        # A symlink install: the link points into /workspace, which exists only inside the container.
        combined_launch="${autoaim_install}/sentry_autoaim_sim/share/sentry_autoaim_sim/launch/combined_sim.launch.py"
        if [[ ! -L "${combined_launch}" && ! -f "${combined_launch}" ]]; then
            echo "The auto-aim workspace has no combined_sim.launch.py. Build it: ./scripts/run-autoaim-docker.sh build"
            exit 1
        fi
        cv_dir="${CV_DETECTION_DIR:-${repo_root}/../CV_Detection}"
        if [[ ! -f "${cv_dir}/yolo_cpp/package.xml" ]]; then
            echo "CV_Detection not found at ${cv_dir}. Clone it (branch gazebo-sim-CV) next to this repository"
            echo "or set CV_DETECTION_DIR."
            exit 1
        fi
        # The compose "autoaim" service mounts these; they must exist and belong to this user first, or
        # Docker creates them as root (as run-autoaim-docker.sh does).
        results_dir="${AUTOAIM_RESULTS_DIR:-${HOME}/sentry_autoaim_runs}"
        mkdir -p "${results_dir}" "${repo_root}/ros_ws/docker_autoaim/"{build,install,log}
        combined_env=("AUTOAIM_CV_DIR=$(cd -- "${cv_dir}" && pwd)" "AUTOAIM_RESULTS_DIR=${results_dir}")
        if [[ "${docker_command[0]}" == sudo ]]; then
            docker_command=(sudo env "${sim_user_ids[@]}" "${combined_env[@]}" docker)
        else
            docker_command=(env "${sim_user_ids[@]}" "${combined_env[@]}" docker)
        fi
        # The "autoaim" service has no GPU runtime of its own: add the GPU file for this host, as
        # run-autoaim-docker.sh does (on WSL2 the d3d12 file is already in compose_files).
        targets_detect_gpu_mode "${docker_command[@]}"
        compose_files=(-f "${repo_root}/compose.sim.yaml")
        if [[ -n "${SIM_GPU_COMPOSE_FILE}" ]]; then
            compose_files+=(-f "${SIM_GPU_COMPOSE_FILE}")
        fi
        domain="${ODIN1_SIM_ROS_DOMAIN_ID:-42}"
        # One Gazebo partition for the run and for everything exec'd into the container later (drive's
        # chase-camera key, gz CLI): the one combined_sim.launch.py picks by default.
        run_arguments=(run --rm --name "${container_name}" --env "ARENA_VARIANT=${ARENA_VARIANT}"
            --env "GZ_PARTITION=autoaim_${domain}")
        if [[ "${headless}" == false ]]; then
            add_display_access
            run_arguments+=(
                --env "DISPLAY=${DISPLAY}"
                --volume "/tmp/.X11-unix:/tmp/.X11-unix:rw"
            )
        fi
        compose "${run_arguments[@]}" autoaim ./scripts/run-autoaim.sh run --combined "${launch_arguments[@]}"
        ;;
    teleop)
        require_running_sim
        "${docker_command[@]}" exec -it "${container_name}" bash -lc \
            "${workspace_setup} && ros2 run sentry_sim wasd_teleop.py"
        ;;
    drive)
        # swerve_controller.py drives the chassis from /cmd_vel (geometry_msgs/Twist, body frame).
        require_running_sim
        if [[ "${1:-}" == --legacy ]]; then
            teleop="if ! ros2 pkg prefix teleop_twist_keyboard >/dev/null 2>&1; then \
                echo 'The sim image has no teleop_twist_keyboard. Rebuild it on the host: ./scripts/run-sim.sh image'; \
                exit 1; fi \
            && exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel"
        else
            teleop="exec ros2 run sentry_sim drive_teleop.py"
        fi
        exec "${docker_command[@]}" exec -it "${container_name}" bash -lc "${workspace_setup} && ${teleop}"
        ;;
    control)
        require_running_sim
        # Only a combined run has robot 2 and its driver: it runs in the auto-aim image, whose compose
        # service sets CV_DETECTION_DIR. run-autoaim.sh control there sources that run's workspace.
        if [[ -z "$("${docker_command[@]}" exec "${container_name}" printenv CV_DETECTION_DIR 2>/dev/null)" ]]; then
            echo "The running simulation is run-sim.sh sim, which has no robot 2 or auto-aim."
            echo "Drive the Sentry with ./scripts/run-sim.sh drive, or start ./scripts/run-sim.sh combined."
            exit 1
        fi
        exec "${docker_command[@]}" exec -it "${container_name}" ./scripts/run-autoaim.sh control "$@"
        ;;
    pitch)
        if [[ $# -ne 1 || ! "$1" =~ ^-?[0-9]+(\.[0-9]+)?$ ]]; then
            echo "pitch needs one angle in radians, for example 0.3."
            exit 2
        fi
        require_running_sim
        "${docker_command[@]}" exec "${container_name}" bash -lc \
            "${workspace_setup} && ros2 topic pub --rate 5 --times 10 /gimbal/pitch_cmd \
                std_msgs/msg/Float64 '{data: $1}'"
        ;;
    check|check-interfaces)
        checker=check_odin1_cloud.py
        if [[ "${command_name}" == check-interfaces ]]; then
            checker=check_part2_interfaces.py
        fi
        require_running_sim
        quoted_arguments=""
        if [[ $# -gt 0 ]]; then
            quoted_arguments="$(printf ' %q' "$@")"
        fi
        "${docker_command[@]}" exec "${container_name}" bash -lc \
            "${workspace_setup} && ros2 run sentry_sim ${checker}${quoted_arguments}"
        ;;
    shell)
        require_running_sim
        "${docker_command[@]}" exec -it "${container_name}" bash -lc \
            "${workspace_setup} && exec bash"
        ;;
    -h|--help)
        usage
        ;;
    *)
        usage
        exit 2
        ;;
esac
