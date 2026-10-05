#!/usr/bin/env bash
# Acceptance test for a running simulation: /clock, Odin1 cloud and IMU, odometry and joint
# state rates, the TF tree, the real-time factor and use_sim_time on every node. Prints
# PASS/FAIL per check; exits 0 only if everything passes.
#
#   ./scripts/smoke_test.sh                         # finds the running sim container, else native
#   ./scripts/smoke_test.sh --container NAME        # a specific container
#   ./scripts/smoke_test.sh --native                # ROS 2 installed on this host
#   ./scripts/smoke_test.sh -- --min-rtf 0.5        # anything after -- goes to smoke_check.py
#
# SMOKE_MIN_RTF sets the real-time factor threshold (default 0.8).
# The simulation must already be running: ./bootstrap.sh, ./scripts/run-sim.sh sim, or
# ros2 launch sentry_sim sim.launch.py.

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mode=auto
container=""
check_args=()

while [[ $# -gt 0 ]]; do
    case "$1" in
        --container) mode=container; container="${2:?--container needs a name}"; shift 2 ;;
        --native) mode=native; shift ;;
        --) shift; check_args=("$@"); break ;;
        -h|--help) sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "Unknown option $1 (use -- before smoke_check.py options)" >&2; exit 2 ;;
    esac
done

check_args=(--min-rtf "${SMOKE_MIN_RTF:-0.8}" "${check_args[@]}")
domain="${ROS_DOMAIN_ID:-${ODIN1_SIM_ROS_DOMAIN_ID:-42}}"

docker_command=(docker)
if command -v docker >/dev/null 2>&1 && ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi

if [[ "${mode}" == auto ]]; then
    mode=native
    if command -v docker >/dev/null 2>&1; then
        container="$("${docker_command[@]}" ps --format '{{.Names}}' 2>/dev/null \
            | grep -E '^ultraviolet-sentry-sim' | head -n 1 || true)"
        [[ -n "${container}" ]] && mode=container
    fi
fi

# The check script is run straight from its install or source location, so it works before
# and after a colcon build of the workspace: the runtime image's /opt/sim_ws, the dev container's
# install_docker (run-sim.sh build), else the bind-mounted source. Never the native ros_ws/install.
find_check='for f in /opt/sim_ws/install/sentry_sim/lib/sentry_sim/smoke_check.py \
    /workspace/ros_ws/install_docker/sentry_sim/lib/sentry_sim/smoke_check.py \
    /workspace/ros_ws/src/sentry_sim/scripts/smoke_check.py; do \
    if [[ -f "$f" ]]; then echo "$f"; break; fi; done'
ros_setup='source /opt/ros/humble/setup.bash; \
    if [[ -f /opt/ros_gz/install/setup.bash ]]; then source /opt/ros_gz/install/setup.bash; fi'

if [[ "${mode}" == container ]]; then
    echo "Smoke test in container ${container}"
    quoted="$(printf ' %q' "${check_args[@]}")"
    exec "${docker_command[@]}" exec "${container}" bash -c \
        "${ros_setup}; check=\"\$(${find_check})\"; \
        if [[ -z \"\${check}\" ]]; then echo 'smoke_check.py not found in the container'; exit 1; fi; \
        python3 \"\${check}\"${quoted}"
fi

echo "Smoke test on this host (ROS_DOMAIN_ID=${domain})"
if ! command -v ros2 >/dev/null 2>&1; then
    ros_setup_file="/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
    if [[ ! -f "${ros_setup_file}" ]]; then
        echo "ROS 2 is not installed on this host and no sim container is running." >&2
        exit 1
    fi
    # ROS setup scripts read unset variables, so relax nounset while sourcing them.
    set +u
    # shellcheck disable=SC1090
    source "${ros_setup_file}"
    set -u
fi
export ROS_DOMAIN_ID="${domain}"
exec python3 "${repo_root}/ros_ws/src/sentry_sim/scripts/smoke_check.py" "${check_args[@]}"
