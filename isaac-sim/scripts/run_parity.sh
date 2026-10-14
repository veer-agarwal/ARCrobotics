#!/usr/bin/env bash
# Run the Gazebo acceptance checkers against a running simulation.
#
#   scripts/run_parity.sh                    Isaac: start the companion nodes, then check
#   scripts/run_parity.sh --no-companions    Gazebo, or Isaac with companions already up
#   scripts/run_parity.sh --domain 77 --min-rtf 0.5 --mode stopped
#
# Phase 1 is done when this passes against Isaac with no change to the
# checkers. They are run from controls_odin1_nav exactly as Gazebo runs them:
#
#   smoke_check.py            /clock, topic rates, TF tree, real-time factor, use_sim_time
#   check_odin1_cloud.py      cloud frame, size, range and field of view
#   check_part2_interfaces.py cloud layout and odometry frames, stamps and drift
#
# Needs ROS 2 Humble at /opt/ros/humble and controls_odin1_nav with its ros_ws
# built (ARC_CONTROLS_ROOT, default ../controls_odin1_nav). The simulation
# must already be running on the same ROS domain.
#
# Domain 42 is the shared sim domain. If a Gazebo sim of yours is already on
# it, pick another domain for the run under test rather than sharing.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONTROLS="${ARC_CONTROLS_ROOT:-${REPO}/../controls_odin1_nav}"
CONTROLS="$(cd "${CONTROLS}" 2>/dev/null && pwd)" || {
    echo "error: controls_odin1_nav not found; set ARC_CONTROLS_ROOT" >&2; exit 1; }

companions=1
domain="${ROS_DOMAIN_ID:-42}"
min_rtf="${SMOKE_MIN_RTF:-0.8}"
mode=any
wait_s=120

usage() { sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }
while [[ $# -gt 0 ]]; do
    case "$1" in
        --no-companions) companions=0; shift ;;
        --domain) domain="${2:?}"; shift 2 ;;
        --min-rtf) min_rtf="${2:?}"; shift 2 ;;
        --mode) mode="${2:?}"; shift 2 ;;
        --wait) wait_s="${2:?}"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "unknown option $1" >&2; usage >&2; exit 2 ;;
    esac
done

# ROS setup scripts read unset variables.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ -f "${CONTROLS}/ros_ws/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${CONTROLS}/ros_ws/install/setup.bash"
fi
set -u
export ROS_DOMAIN_ID="${domain}"

scripts="${CONTROLS}/ros_ws/src/sentry_sim/scripts"
# check_part2_interfaces.py imports sentry_sim.part2_validation from source.
export PYTHONPATH="${CONTROLS}/ros_ws/src/sentry_sim${PYTHONPATH:+:${PYTHONPATH}}"
logs="$(mktemp -d -t arc_isaac_parity.XXXXXX)"

launch_pid=""
cleanup() {
    if [[ -n "${launch_pid}" ]] && kill -0 "${launch_pid}" 2>/dev/null; then
        # The launch runs in its own session; signal that whole group only.
        kill -INT -- "-${launch_pid}" 2>/dev/null || true
        for _ in $(seq 50); do kill -0 "${launch_pid}" 2>/dev/null || break; sleep 0.1; done
        kill -KILL -- "-${launch_pid}" 2>/dev/null || true
    fi
}
trap cleanup EXIT

echo "parity run on ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, logs in ${logs}"
if [[ "${companions}" -eq 1 ]]; then
    setsid ros2 launch "${REPO}/launch/companions.launch.py" \
        > "${logs}/companions.log" 2>&1 &
    launch_pid=$!
    echo "companions started (pid ${launch_pid})"
fi

failed=0
check() {
    local name="$1"; shift
    echo
    echo "=== ${name} ==="
    if python3 "$@" > "${logs}/${name}.log" 2>&1; then
        grep -E '^(PASS|FAIL)|PASS:|FAIL:' "${logs}/${name}.log" || true
        echo "--- ok"
    else
        grep -E 'PASS|FAIL|Error|Traceback' "${logs}/${name}.log" || tail -n 5 "${logs}/${name}.log"
        echo "--- FAILED (${logs}/${name}.log)"
        failed=1
    fi
}

# smoke_check waits up to --wait for /clock, so it also absorbs the start-up.
check smoke_check "${scripts}/smoke_check.py" --wait "${wait_s}" --min-rtf "${min_rtf}"
check check_odin1_cloud "${scripts}/check_odin1_cloud.py"
check check_part2_interfaces "${scripts}/check_part2_interfaces.py" --mode "${mode}"

if [[ "${companions}" -eq 1 ]] && grep -qE 'process has died|Traceback' "${logs}/companions.log"; then
    echo
    echo "companion launch reported errors: ${logs}/companions.log"
    failed=1
fi

echo
if [[ "${failed}" -eq 0 ]]; then echo "PARITY PASSED"; else echo "PARITY FAILED"; fi
exit "${failed}"
