#!/usr/bin/env bash
# Gate 1 for the Gazebo backend: can this machine build and run the existing
# Gazebo Sentry simulation? Read-only. Run on the AGX:  ./arc bench gate1 gazebo
#
# Gazebo Harmonic + ros_gz come from the controls_odin1_nav sim image
# (ADR 0031). On arm64 that image builds ros_gz from source; ADR 0031 lists the
# arm64 build and GPU lidar rendering on the AGX as not yet verified, so this
# gate's real answer is: does `./arc bootstrap` then `./arc check --live` pass?
set -uo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=check_common.sh
source "${here}/check_common.sh"
repo="$(cd "${here}/../.." && pwd)"

echo "# gate1 gazebo $(hostname) $(date -Iseconds)"
platform_report
probe sim_image bash -c 'docker image inspect --format "{{.Id}}" robomaster-nav:humble-sim'
probe controls_checkout bash -c "git -C '${repo}/deps/controls_odin1_nav' rev-parse --short HEAD"
probe targets_agx_jetpack bash -c "grep -m1 '^AGX_JETPACK=' '${repo}/deps/controls_odin1_nav/config/targets.env'"
echo
echo "Next, if the image is missing:  ./arc bootstrap"
echo "Then the real gate:             ./arc check --live"
