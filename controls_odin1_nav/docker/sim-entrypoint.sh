#!/usr/bin/env bash
# Entrypoint of the runtime sim image: source ROS 2, ros_gz (arm64 source build)
# and the prebuilt sentry_sim workspace, then run the given command.
set -e
mkdir -p "${HOME}" "${ROS_LOG_DIR:-${HOME}/ros_log}"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ -f /opt/ros_gz/install/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros_gz/install/setup.bash
fi
# shellcheck disable=SC1091
source /opt/sim_ws/install/setup.bash
exec "$@"
