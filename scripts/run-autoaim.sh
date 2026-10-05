#!/usr/bin/env bash
# Build and run the auto-aim simulation (ros_ws/src/sentry_autoaim_sim) on this machine.
#
#   ./scripts/run-autoaim.sh build
#   ./scripts/run-autoaim.sh run [--lite] [LAUNCH_ARGUMENTS...]     e.g. trajectory:=strafe amplitude:=0.8
#        --lite (or GAZEBO_LITE=1): lighter rendering for WSL2/WSLg (no shadows, no RViz).
#        Default: gimbal_mode:=fixed (fixed camera; the gimbal never moves). gimbal_mode:=tracking runs the
#        Type C gimbal emulation.
#   ./scripts/run-autoaim.sh sweep KEY V1 V2 ... -- [LAUNCH_ARGUMENTS...]
#        one scored headless run per value. KEY is a launch argument (plant_tau_s, latency_s, ...) or a
#        CV_Detection parameter as NODE.PARAM, e.g.
#        sweep aim_solver_node.actuator_delay_s 0 0.1 0.2 -- trajectory:=constant
#   ./scripts/run-autoaim.sh drive [--legacy]   drive the Sentry from the keyboard (W/S A/D Q/E,
#        sentry_sim drive_teleop.py on /cmd_vel; --legacy: teleop_twist_keyboard) while a
#        gimbal_mode:=tracking run is up. In fixed mode the camera is camera_pose and would not follow.
#   ./scripts/run-autoaim.sh drive-target [--legacy]   the same for the target, on /aim_target/cmd_vel,
#        during a trajectory:=keyboard run (any gimbal_mode).
#
# The simulation runs CV_Detection's real tracker, processor and solver, so it builds CV_Detection's
# cv_auto_aim_interfaces and yolo_cpp from a checkout of branch gazebo-sim-CV next to this repository
# (override with CV_DETECTION_DIR). Needs ROS 2 Humble, Gazebo Harmonic and ros_gz installed natively,
# as for ./bootstrap.sh desktop --native. Runs on ROS domain 42 (ODIN1_SIM_ROS_DOMAIN_ID).
# Results: ~/sentry_autoaim_runs/summary.csv and one run_*.csv per run.

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cv_dir="${CV_DETECTION_DIR:-${repo_root}/../CV_Detection}"
# shellcheck source=lib/targets.sh
source "${repo_root}/scripts/lib/targets.sh"
targets_load

usage() { sed -n '2,23p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

ros_source() {
    set +u
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
    if [[ -f "${repo_root}/ros_ws/install/setup.bash" ]]; then
        # shellcheck disable=SC1091
        source "${repo_root}/ros_ws/install/setup.bash"
    fi
    set -u
}

build() {
    if [[ ! -f "${cv_dir}/yolo_cpp/package.xml" ]]; then
        echo "CV_Detection not found at ${cv_dir}. Clone it (branch gazebo-sim-CV) next to this" >&2
        echo "repository or set CV_DETECTION_DIR." >&2
        exit 1
    fi
    echo "CV_Detection: ${cv_dir} ($(git -C "${cv_dir}" rev-parse --abbrev-ref HEAD 2>/dev/null || echo '?'))"
    ros_source
    cd "${repo_root}/ros_ws"
    colcon build --symlink-install \
        --base-paths src/sentry_sim src/sentry_autoaim_sim \
            "${cv_dir}/cv_auto_aim_interfaces" "${cv_dir}/yolo_cpp" \
        --packages-up-to sentry_autoaim_sim \
        --cmake-args -DBUILD_TESTING=OFF
}

launch() {
    ros_source
    export ROS_DOMAIN_ID="${ODIN1_SIM_ROS_DOMAIN_ID:-42}"
    ros2 launch sentry_autoaim_sim autoaim_sim.launch.py "$@"
}

# teleop TOPIC [--legacy]: keyboard teleop publishing Twist on TOPIC. The camera key (C) talks to this
# run's Gazebo GUI, which uses the partition autoaim_<domain>.
teleop() {
    local topic="$1"
    export GZ_PARTITION="autoaim_${ROS_DOMAIN_ID}"
    if [[ "${2:-}" == --legacy ]]; then
        if ! ros2 pkg prefix teleop_twist_keyboard >/dev/null 2>&1; then
            echo "teleop_twist_keyboard is missing: sudo apt install ros-${ROS_DISTRO}-teleop-twist-keyboard" >&2
            exit 1
        fi
        exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:="${topic}"
    fi
    exec ros2 run sentry_sim drive_teleop.py --ros-args -r cmd_vel:="${topic}"
}

drive() {
    ros_source
    export ROS_DOMAIN_ID="${ODIN1_SIM_ROS_DOMAIN_ID:-42}"
    local mode
    mode="$(ros2 param get /typec_gimbal_emulator mode 2>/dev/null | sed -n 's/^String value is: //p' || true)"
    if [[ -z "${mode}" ]]; then
        echo "No auto-aim simulation is running on ROS domain ${ROS_DOMAIN_ID}." >&2
        echo "Start one first: ./scripts/run-autoaim.sh run gimbal_mode:=tracking" >&2
        exit 1
    fi
    if [[ "${mode}" != tracking ]]; then
        echo "The running auto-aim simulation uses gimbal_mode:=${mode}: the camera is the fixed camera_pose," >&2
        echo "so driving the Sentry would move the robot away from the camera being scored." >&2
        echo "Restart it with: ./scripts/run-autoaim.sh run gimbal_mode:=tracking" >&2
        exit 1
    fi
    # swerve_controller.py drives the chassis from /cmd_vel; the gimbal holds its world heading.
    teleop /cmd_vel "$@"
}

drive_target() {
    ros_source
    export ROS_DOMAIN_ID="${ODIN1_SIM_ROS_DOMAIN_ID:-42}"
    local trajectory
    trajectory="$(ros2 param get /aim_target_driver trajectory 2>/dev/null \
        | sed -n 's/^String value is: //p' || true)"
    if [[ -z "${trajectory}" ]]; then
        echo "No auto-aim simulation is running on ROS domain ${ROS_DOMAIN_ID}." >&2
        echo "Start one first: ./scripts/run-autoaim.sh run trajectory:=keyboard" >&2
        exit 1
    fi
    if [[ "${trajectory}" != keyboard ]]; then
        echo "The running auto-aim simulation moves the target along trajectory:=${trajectory}." >&2
        echo "Restart it with: ./scripts/run-autoaim.sh run trajectory:=keyboard" >&2
        exit 1
    fi
    # aim_target_driver.py integrates these in the target frame: W/S along the plate's facing, A/D
    # sideways, Q/E turn.
    teleop /aim_target/cmd_vel "$@"
}

if [[ $# -lt 1 ]]; then
    usage
    exit 2
fi
command_name="$1"
shift
case "${command_name}" in
    build) build ;;
    run)
        arguments=()
        for argument in "$@"; do
            if [[ "${argument}" == --lite ]]; then arguments+=(lite:=true); else arguments+=("${argument}"); fi
        done
        launch "${arguments[@]}"
        ;;
    drive) drive "$@" ;;
    drive-target) drive_target "$@" ;;
    sweep)
        key="${1:?sweep needs a parameter name}"
        shift
        values=()
        while [[ $# -gt 0 && "$1" != "--" ]]; do
            values+=("$1")
            shift
        done
        [[ "${1:-}" == "--" ]] && shift
        launch_file="${repo_root}/ros_ws/src/sentry_autoaim_sim/launch/autoaim_sim.launch.py"
        if [[ "${key}" != *.* ]] && ! grep -q "'${key}':" "${launch_file}"; then
            # ros2 launch ignores unknown arguments, which would make every run identical.
            echo "${key} is not an autoaim_sim.launch.py argument. For a CV_Detection parameter use" >&2
            echo "NODE.PARAM, e.g. aim_solver_node.actuator_delay_s." >&2
            exit 2
        fi
        for value in "${values[@]}"; do
            echo "=== ${key}=${value}"
            if [[ "${key}" == *.* ]]; then
                setting="aim_set:=${key}=${value}"
            else
                setting="${key}:=${value}"
            fi
            launch headless:=true duration_s:="${SWEEP_DURATION_S:-20}" \
                run_label:="${key}_${value}" "${setting}" "$@" || true
        done
        echo "Results appended to ~/sentry_autoaim_runs/summary.csv"
        ;;
    -h|--help) usage ;;
    *) usage; exit 2 ;;
esac
