#!/usr/bin/env bash
# Build and run the auto-aim simulation (ros_ws/src/sentry_autoaim_sim) on this machine.
#
#   ./scripts/run-autoaim.sh build
#   ./scripts/run-autoaim.sh run [--lite] [--control] [--combined] [LAUNCH_ARGUMENTS...]   e.g. trajectory:=strafe amplitude:=0.8
#        --lite (or GAZEBO_LITE=1): lighter rendering for WSL2/WSLg (no shadows, no RViz).
#        --combined: combined_sim.launch.py, the nav sim and the auto-aim sim on one Sentry: the same run
#        with gimbal_mode:=tracking, the operator camera and an RViz that also shows the Odin1 cloud.
#        In Docker: ./scripts/run-autoaim-docker.sh run --combined, or ./scripts/run-sim.sh combined.
#        --control: one terminal for everything. The launch runs in the background with its output in a
#        log file, and the interactive controller takes this terminal: drive the Sentry, drive the
#        target, switch the target's trajectory, pause it (TAB actor, WASD/QE drive, P pause, M manual,
#        1-5 trajectory, H help). Ctrl-C or ESC stops the controller and the simulation together, and
#        the log path and its last lines are printed. Without it the launch keeps this terminal, exactly
#        as before. A headless or timed (duration_s) run, or a run whose stdin is not a terminal, stays
#        non-interactive and says so.
#        Default: gimbal_mode:=fixed (fixed camera; the gimbal never moves). gimbal_mode:=tracking runs the
#        Type C gimbal emulation.
#   ./scripts/run-autoaim.sh sweep KEY V1 V2 ... -- [LAUNCH_ARGUMENTS...]
#        one scored headless run per value. KEY is a launch argument (plant_tau_s, latency_s, ...) or a
#        CV_Detection parameter as NODE.PARAM, e.g.
#        sweep aim_solver_node.actuator_delay_s 0 0.1 0.2 -- trajectory:=constant
#   ./scripts/run-autoaim.sh control   ONE interactive controller for a running simulation: drive the
#        Sentry, drive the target, and switch the target between manual driving and its automatic
#        trajectories, from a single terminal. TAB switches actor, P pauses the target, M manual,
#        1-5 trajectory, H help, ESC quit. (drive and drive-target below still work.)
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
# shellcheck source=lib/control_mode.sh
source "${repo_root}/scripts/lib/control_mode.sh"
targets_load

usage() { sed -n '2,36p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

ros_source() {
    set +u
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
    # /opt/ros_gz exists only in the arm64 sim image, where ros_gz is built from source (as run-sim.sh).
    if [[ -f /opt/ros_gz/install/setup.bash ]]; then
        # shellcheck disable=SC1091
        source /opt/ros_gz/install/setup.bash
    fi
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

# The launch file a run starts: run --combined switches it to combined_sim.launch.py.
launch_file=autoaim_sim.launch.py

launch() {
    ros_source
    export ROS_DOMAIN_ID="${ODIN1_SIM_ROS_DOMAIN_ID:-42}"
    ros2 launch sentry_autoaim_sim "${launch_file}" "$@"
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

# ---- run --control: the launch in the background, the controller in this terminal -------------------
# Both run in this shell's process group, so one Ctrl-C from the terminal reaches the controller and the
# launch together. ESC quits the controller, and then the launch is stopped here. The controller reads
# the keyboard in cbreak mode, which leaves SIGINT and output processing alone.
launch_pid=""
control_log=""

# Where the launch output goes: the log directory under the run directory, which is on the host in
# Docker (the ~/sentry_autoaim_runs mount), next to summary.csv and the per-run CSVs.
control_log_file() {
    local directory="${HOME}/sentry_autoaim_runs" argument
    for argument in "$@"; do
        if [[ "${argument}" == log_dir:=* ]]; then
            directory="${argument#log_dir:=}"
        fi
    done
    directory="${directory/#\~/${HOME}}/logs"
    mkdir -p "${directory}"
    echo "${directory}/autoaim_$(date +%Y%m%d_%H%M%S).log"
}

stop_launch() {
    local pid="${launch_pid}" watchdog
    launch_pid=""
    [[ -n "${pid}" ]] || return 0
    # The launch is its own process group leader (set -m above), so interrupt the whole group: the
    # launch, its nodes and the Gazebo server it spawned, the same way bootstrap.sh stops a native run.
    kill -INT -- "-${pid}" 2>/dev/null || kill -INT "${pid}" 2>/dev/null || true
    # `wait` is what reaps the launch, so it is also the only reliable way to know it is gone: a child
    # that has exited but not been waited for still answers kill -0. A detached watchdog escalates to
    # SIGTERM if the shutdown hangs (sim.launch.py stops Gazebo itself, which takes a moment).
    { sleep "${CONTROL_STOP_S:-15}"
      if kill -0 "${pid}" 2>/dev/null; then kill -TERM -- "-${pid}" 2>/dev/null || true; fi
    } >/dev/null 2>&1 &
    watchdog=$!
    wait "${pid}" 2>/dev/null || true
    kill "${watchdog}" 2>/dev/null || true
    wait "${watchdog}" 2>/dev/null || true
}

# Wait until aim_target_driver answers, which means Gazebo loaded the world, the robot and the target
# spawned and the aim stack is up. Fails if the launch dies first.
wait_for_simulation() {
    local log="$1" deadline=$((SECONDS + ${CONTROL_WAIT_S:-180}))
    printf 'starting the simulation (Gazebo, the target and the aim stack) ...'
    while [[ "${SECONDS}" -lt "${deadline}" ]]; do
        if ! kill -0 "${launch_pid}" 2>/dev/null; then
            printf ' failed\n'
            echo "The launch exited before the simulation was ready; see ${log}" >&2
            return 1
        fi
        if ros2 param get /aim_target_driver trajectory >/dev/null 2>&1; then
            printf ' ready\n'
            return 0
        fi
        printf '.'
        sleep 1
    done
    printf ' timed out\n'
    echo "aim_target_driver did not answer within ${CONTROL_WAIT_S:-180} s; see ${log}" >&2
    echo "(CONTROL_WAIT_S raises the wait; a slow machine or software rendering needs longer)" >&2
    return 1
}

run_with_control() {
    ros_source
    export ROS_DOMAIN_ID="${ODIN1_SIM_ROS_DOMAIN_ID:-42}"
    # The controller's camera key talks to this run's Gazebo, which uses this partition.
    export GZ_PARTITION="autoaim_${ROS_DOMAIN_ID}"
    local status=0
    control_log="$(control_log_file "$@")"
    echo "launch log: ${control_log}"
    echo "            follow it elsewhere with: tail -f ${control_log}"
    # Job control for this one command. Without it, bash starts an asynchronous command in a
    # non-interactive shell with SIGINT set to IGNORE, and then neither Ctrl-C nor an explicit kill -INT
    # reaches the launch (measured: the handler never runs). With it, the launch is its own process
    # group leader with the default disposition, so stop_launch can interrupt the group - the launch,
    # its nodes and the Gazebo server it spawned.
    # stdin goes to /dev/null: only the controller reads the keyboard, and a background process that
    # tried to would be stopped with SIGTTIN.
    set -m
    ros2 launch sentry_autoaim_sim "${launch_file}" "$@" >"${control_log}" 2>&1 </dev/null &
    launch_pid=$!
    set +m
    # However this shell ends, the simulation is stopped and the log is pointed at.
    trap 'stop_launch; log_tail "${control_log}"' EXIT
    # Ctrl-C reaches every process in the terminal's foreground group, this shell included. Turning it
    # into a normal exit lets the EXIT trap finish: without this, the shell dies with SIGINT still
    # pending and the stop-and-report can be cut off part way. 130 is the usual status for Ctrl-C.
    trap 'exit 130' INT
    if ! wait_for_simulation "${control_log}"; then
        return 1
    fi
    # Not exec: this shell has to outlive the controller to stop the launch.
    resolve_control_command
    "${control_cmd[@]}" || status=$?
    stop_launch
    return "${status}"
}

log_tail() {
    local log="$1"
    [[ -f "${log}" ]] || return 0
    echo
    echo "launch log: ${log} (last 8 lines)"
    tail -n 8 "${log}" | sed 's/^/  /'
}

# One controller for both actors (sentry_autoaim_sim/scripts/autoaim_control.py). It connects to a
# running simulation and never starts or stops nodes; the target's automatic trajectories stay with
# aim_target_driver.py, which it drives through that node's parameters.
# The command that runs autoaim_control.py, into control_cmd.
# colcon installs the scripts it knew about at build time, so a workspace built before this one existed
# makes "ros2 run" report "No executable found". Fall back to the source copy then, and say what to
# rebuild; the script adds the source tree to its own import path for the same reason.
control_cmd=()
resolve_control_command() {
    local installed source_copy
    installed="${repo_root}/ros_ws/install/sentry_autoaim_sim/lib/sentry_autoaim_sim/autoaim_control.py"
    source_copy="${repo_root}/ros_ws/src/sentry_autoaim_sim/scripts/autoaim_control.py"
    if [[ -x "${installed}" ]]; then
        control_cmd=(ros2 run sentry_autoaim_sim autoaim_control.py)
        return 0
    fi
    if [[ -f "${source_copy}" ]]; then
        echo "autoaim_control.py is not in the built workspace yet, so this runs the source copy." >&2
        echo "Install it with: ./scripts/run-autoaim.sh build" >&2
        control_cmd=(python3 "${source_copy}")
        return 0
    fi
    echo "autoaim_control.py not found in ${installed} or ${source_copy}." >&2
    exit 1
}

control() {
    ros_source
    export ROS_DOMAIN_ID="${ODIN1_SIM_ROS_DOMAIN_ID:-42}"
    export GZ_PARTITION="autoaim_${ROS_DOMAIN_ID}"
    resolve_control_command
    exec "${control_cmd[@]}" "$@"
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
        want_control=0
        for argument in "$@"; do
            case "${argument}" in
                --lite) arguments+=(lite:=true) ;;
                --control) want_control=1 ;;
                --combined) launch_file=combined_sim.launch.py ;;
                *) arguments+=("${argument}") ;;
            esac
        done
        if [[ "${want_control}" -eq 1 ]]; then
            reason="$(control_mode_reason "$(interactive_stdin)" "${arguments[@]}")"
            if [[ -n "${reason}" ]]; then
                echo "--control: ${reason}; running the launch in this terminal instead." >&2
                launch "${arguments[@]}"
            else
                run_with_control "${arguments[@]}"
            fi
        else
            launch "${arguments[@]}"
        fi
        ;;
    control) control "$@" ;;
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
