#!/usr/bin/env bash
# Build and run the auto-aim simulation (ros_ws/src/sentry_autoaim_sim) on this machine.
#
#   ./scripts/run-autoaim.sh build
#   ./scripts/run-autoaim.sh run [LAUNCH_ARGUMENTS...]     e.g. trajectory:=strafe amplitude:=0.8
#        Default: gimbal_mode:=fixed (fixed camera; the gimbal never moves). gimbal_mode:=tracking runs the
#        Type C gimbal emulation.
#   ./scripts/run-autoaim.sh sweep KEY V1 V2 ... -- [LAUNCH_ARGUMENTS...]
#        one scored headless run per value. KEY is a launch argument (plant_tau_s, latency_s, ...) or a
#        CV_Detection parameter as NODE.PARAM, e.g.
#        sweep aim_solver_node.actuator_delay_s 0 0.1 0.2 -- trajectory:=constant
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

usage() { sed -n '2,17p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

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

if [[ $# -lt 1 ]]; then
    usage
    exit 2
fi
command_name="$1"
shift
case "${command_name}" in
    build) build ;;
    run) launch "$@" ;;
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
