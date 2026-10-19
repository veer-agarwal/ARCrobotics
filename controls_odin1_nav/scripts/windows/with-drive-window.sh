#!/usr/bin/env bash
# Start a simulation in this terminal and, once it is up, open a second Windows terminal that drives the
# Sentry. Used by scripts/windows/odin1-sim.bat and autoaim-sim.bat (WSL2 only: it opens the window with
# cmd.exe start).
#
#   with-drive-window.sh odin1   RUN_SIM_ARGS...       e.g. sim world:=test_arena, or combined
#   with-drive-window.sh autoaim RUN_AUTOAIM_ARGS...   e.g. run trajectory:=strafe gimbal_mode:=tracking
#
# Only "sim" and "combined" (odin1) and "run" (autoaim) open a drive window; other commands just run.
# For "combined" the window is the one controller (run-sim.sh control: W/A/S/D the Sentry, I/J/K/L robot
# 2, the arrow keys spin it), opened once robot 2's driver answers too. The drive window
# opens when the simulation answers: odin1, the container is up and /clock, /robot/odometry and
# /odin1/cloud_raw publish; autoaim, the aim stack's gimbal emulator and target driver answer and
# /robot/odometry publishes. Then it runs run-sim.sh drive, or for the auto-aim sim run-autoaim.sh
# drive (gimbal_mode:=tracking) or drive-target (trajectory:=keyboard); a gimbal_mode:=fixed run is not
# drivable and gets no window.
#
# Closing the drive window ends only the driver. When the simulation ends (or its window is closed), the
# drive window's watcher stops the driver and the window closes.
#
# Internal: with-drive-window.sh --drive-window SIM_PID COMMAND...   (what the second window runs)

set -uo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
domain="${ODIN1_SIM_ROS_DOMAIN_ID:-42}"

kill_tree() {   # TERM a process and all its descendants
    local pid child
    for child in $(ps -o pid= --ppid "$1" 2>/dev/null); do
        kill_tree "${child}"
    done
    kill -TERM "$1" 2>/dev/null || true
}

# ---- the second window ------------------------------------------------------------------------
if [[ "${1:-}" == --drive-window ]]; then
    sim_pid="$2"
    shift 2
    cd "${repo_root}" || exit 1
    # Started in the background so this shell can watch the simulation; bash gives a background job
    # /dev/null as stdin, so open_drive_window wraps the command as: bash -c 'exec CMD </dev/tty'.
    "$@" &
    drive_pid=$!
    while kill -0 "${sim_pid}" 2>/dev/null && kill -0 "${drive_pid}" 2>/dev/null; do
        sleep 1
    done
    if kill -0 "${drive_pid}" 2>/dev/null; then   # the simulation ended: stop the driver, close
        kill_tree "${drive_pid}"
        wait "${drive_pid}" 2>/dev/null
        exit 0
    fi
    wait "${drive_pid}"
    rc=$?
    # The driver also ends when the simulation stops underneath it (the container goes first); give
    # the simulation a moment to finish before treating this as the driver's own error.
    for _ in $(seq 10); do
        kill -0 "${sim_pid}" 2>/dev/null || exit 0
        sleep 1
    done
    if [[ "${rc}" -ne 0 ]]; then
        echo "drive exited with code ${rc}. Press any key to close."
        while kill -0 "${sim_pid}" 2>/dev/null; do
            read -r -s -n 1 -t 1 _ && break
        done
    fi
    exit "${rc}"
fi
kind="${1:?usage: with-drive-window.sh odin1|autoaim ARGS...}"
shift

docker_cmd=(docker)
if [[ "${kind}" == odin1 ]] && ! docker info >/dev/null 2>&1; then
    docker_cmd=(sudo -n docker)   # run-sim.sh asked for the password in this terminal first
fi

odin1_ready() {
    "${docker_cmd[@]}" exec ultraviolet-sentry-sim bash -c \
        'source /opt/ros/humble/setup.bash
         for topic in /clock /robot/odometry /odin1/cloud_raw; do
             timeout 10 ros2 topic echo --once --no-arr "${topic}" >/dev/null 2>&1 || exit 1
         done' >/dev/null 2>&1
}

# combined: also the target's driver, which the controller talks to.
combined_ready() {
    odin1_ready && "${docker_cmd[@]}" exec ultraviolet-sentry-sim bash -c \
        'source /opt/ros/humble/setup.bash
         timeout 10 ros2 param get /aim_target_driver trajectory' >/dev/null 2>&1
}

autoaim_param() {   # NODE PARAM -> value, or nothing
    ros2 param get "$1" "$2" 2>/dev/null | sed -n 's/^String value is: //p' || true
}

open_drive_window() {   # COMMAND... in a new Windows terminal titled "Sentry drive"
    local distro="${WSL_DISTRO_NAME:-Ubuntu-22.04}" quoted
    quoted="$(printf ' %q' "$@")"
    # cmd.exe needs a Windows working directory; the new window runs in the same distro, so it sees
    # this shell's PID.
    (cd /mnt/c 2>/dev/null || cd /; cmd.exe /c start "Sentry drive" wsl.exe -d "${distro}" -e \
        env "ODIN1_SIM_ROS_DOMAIN_ID=${domain}" bash "${repo_root}/scripts/windows/with-drive-window.sh" \
        --drive-window "$$" bash -c "exec${quoted} </dev/tty" >/dev/null 2>&1)
}

open_when_ready() {
    local drive=()
    if [[ "${kind}" == odin1 && "${sim_command}" == combined ]]; then
        until combined_ready; do
            sleep 2
        done
        drive=("${repo_root}/scripts/run-sim.sh" control)
    elif [[ "${kind}" == odin1 ]]; then
        until odin1_ready; do
            sleep 2
        done
        drive=("${repo_root}/scripts/run-sim.sh" drive)
    else
        set +u
        # shellcheck disable=SC1091
        source /opt/ros/humble/setup.bash
        [[ -f "${repo_root}/ros_ws/install/setup.bash" ]] && source "${repo_root}/ros_ws/install/setup.bash"
        set -u
        export ROS_DOMAIN_ID="${domain}"
        local mode="" trajectory=""
        until [[ -n "${mode}" && -n "${trajectory}" ]] \
            && timeout 10 ros2 topic echo --once /robot/odometry >/dev/null 2>&1; do
            sleep 2
            mode="$(autoaim_param /typec_gimbal_emulator mode)"
            trajectory="$(autoaim_param /aim_target_driver trajectory)"
        done
        if [[ "${trajectory}" == keyboard ]]; then
            drive=("${repo_root}/scripts/run-autoaim.sh" drive-target)
        elif [[ "${mode}" == tracking ]]; then
            drive=("${repo_root}/scripts/run-autoaim.sh" drive)
        else
            echo "[with-drive-window] gimbal_mode:=${mode}: the Sentry is not drivable, no drive window" \
                 "(use gimbal_mode:=tracking, or trajectory:=keyboard to drive the target)."
            return
        fi
    fi
    echo "[with-drive-window] simulation is up: opening the drive window (${drive[*]##*/})"
    open_drive_window "${drive[@]}"
}

sim_command="${1:-}"
case "${kind}" in
    # run-sim.sh sim (drive) and combined (the controller, which also drives robot 2, so even a
    # gimbal_mode:=fixed run gets it).
    odin1) sim=("${repo_root}/scripts/run-sim.sh" "$@")
           drivable=$([[ "${sim_command}" == sim || "${sim_command}" == combined ]] && echo 1) ;;
    autoaim) sim=("${repo_root}/scripts/run-autoaim.sh" "$@"); drivable=$([[ "${1:-}" == run ]] && echo 1) ;;
    *) echo "unknown simulation ${kind} (odin1 or autoaim)" >&2; exit 2 ;;
esac

opener=""
if [[ -n "${drivable}" ]]; then
    open_when_ready &
    opener=$!
fi
"${sim[@]}"
rc=$?
if [[ -n "${opener}" ]]; then
    kill_tree "${opener}"
fi
exit "${rc}"
