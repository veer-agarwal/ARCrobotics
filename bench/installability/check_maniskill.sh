#!/usr/bin/env bash
# Gate 1 for ManiSkill/SAPIEN: can its software stack exist on this machine at
# all? Read-only; nothing is installed. Run on the AGX:  ./arc bench gate1 maniskill
#
# TR-Simulation-ARCTIC-2026 asks for Ubuntu 22.04, ROS 2 Humble, Python 3.10, a
# Vulkan GPU, torch and mani_skill==3.0.0b22. SAPIEN ships compiled wheels;
# whether one exists for aarch64 + this Python is the first unknown. If any
# wheel below is NOT available, ManiSkill cannot run here without building
# SAPIEN from source, and that is the gate-1 answer.
set -uo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=check_common.sh
source "${here}/check_common.sh"
repo="$(cd "${here}/../.." && pwd)"
req="${repo}/deps/TR-Simulation-ARCTIC-2026/src/tr-simulation-maniskill/requirements.txt"

echo "# gate1 maniskill $(hostname) $(date -Iseconds)"
platform_report
probe ros_humble bash -c 'ls -d /opt/ros/humble'
probe trsim_checkout bash -c "git -C '${repo}/deps/TR-Simulation-ARCTIC-2026' rev-parse --short HEAD"
if [[ -f "${req}" ]]; then
    echo "requirements=$(grep -vE '^\s*(#|$)' "${req}" | tr '\n' ' ')"
else
    echo "requirements=unknown (run ./arc bootstrap --only TR-Simulation-ARCTIC-2026)"
fi
wheel_available 'mani_skill==3.0.0b22'
wheel_available 'sapien'
wheel_available 'torch'
wheel_available 'coacd'
echo
echo "Gate 1 passes only if every wheel above is available, Vulkan finds the GPU,"
echo "and TR-Sim's own README steps then start a world. Record the result in"
echo "bench/results/ with:  ./arc bench gate1 maniskill > bench/results/gate1-maniskill-\$(hostname).txt"
