#!/usr/bin/env bash
# Everything in Phase 1 that runs without Isaac Sim, in one command.
#
#   scripts/check_phase1.sh                 unit tests, source lock, then the
#                                           parity checkers against a headless
#                                           Gazebo run started here
#   scripts/check_phase1.sh --domain 80     use another ROS domain for that run
#   scripts/check_phase1.sh --no-gazebo     skip Gazebo; checkers against a sim
#                                           already running on --domain
#
# The Gazebo run is the baseline Isaac must match: if the checkers fail here,
# the harness or controls_odin1_nav is at fault, not Isaac.
#
# The Gazebo run uses ROS domain 77 by default, never 42, so a sim you already
# have open on 42 is not touched. Needs ROS 2 Humble with Gazebo Harmonic
# (ros-humble-ros-gzharmonic) and controls_odin1_nav's ros_ws built natively.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONTROLS="${ARC_CONTROLS_ROOT:-${REPO}/../controls_odin1_nav}"
domain=77
gazebo=1

while [[ $# -gt 0 ]]; do
    case "$1" in
        --domain) domain="${2:?}"; shift 2 ;;
        --no-gazebo) gazebo=0; shift ;;
        -h|--help) sed -n '2,17p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done
if [[ "${gazebo}" -eq 1 && "${domain}" == 42 ]]; then
    echo "error: the Gazebo run here would share domain 42 with your own sim; pick another" >&2
    exit 2
fi

cd "${REPO}"
export PYTHONDONTWRITEBYTECODE=1
failed=0
step() {
    local name="$1"; shift
    echo
    echo "=== ${name} ==="
    if "$@"; then echo "--- ok"; else echo "--- FAILED"; failed=1; fi
}

step "unit tests" python3 -m unittest discover -s tests/unit -t .
step "sources match the lock" python3 scripts/check_sources.py

sim_pid=""
cleanup() {
    if [[ -n "${sim_pid}" ]] && kill -0 "${sim_pid}" 2>/dev/null; then
        echo "stopping the Gazebo run"
        # The launch runs in its own session; signal that whole group only.
        kill -INT -- "-${sim_pid}" 2>/dev/null || true
        for _ in $(seq 100); do kill -0 "${sim_pid}" 2>/dev/null || break; sleep 0.1; done
        kill -KILL -- "-${sim_pid}" 2>/dev/null || true
    fi
}
trap cleanup EXIT

if [[ "${gazebo}" -eq 1 ]]; then
    log="$(mktemp -t arc_isaac_gazebo.XXXXXX.log)"
    echo
    echo "=== headless Gazebo baseline on ROS_DOMAIN_ID=${domain} (log ${log}) ==="
    setsid bash -c '
        set +u
        source /opt/ros/humble/setup.bash
        source "$1/ros_ws/install/setup.bash"
        export ROS_DOMAIN_ID="$2"
        exec ros2 launch sentry_sim sim.launch.py headless:=true rviz:=false
    ' _ "${CONTROLS}" "${domain}" > "${log}" 2>&1 &
    sim_pid=$!
fi

# run_parity.sh waits up to two minutes for /clock, which covers Gazebo starting.
step "parity checkers" scripts/run_parity.sh --no-companions --domain "${domain}"

echo
if [[ "${failed}" -eq 0 ]]; then echo "PHASE 1 CHECKS PASSED"; else echo "PHASE 1 CHECKS FAILED"; fi
exit "${failed}"
