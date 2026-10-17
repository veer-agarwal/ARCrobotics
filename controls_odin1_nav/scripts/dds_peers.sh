#!/usr/bin/env bash
# Write a Fast DDS profile that discovers the given machines by unicast, for split-host runs
# (simulation on one machine, ROS 2 nodes on another). Run it on every machine involved,
# listing the OTHER machines' IP addresses:
#
#   ./scripts/dds_peers.sh 192.168.1.31                 # prints the exports to use
#   eval "$(./scripts/dds_peers.sh --export 192.168.1.31)"
#
# bootstrap.sh does the same for its container when SIM_DDS_PEERS="IP [IP...]" is set.
# All machines must use the same ROS_DOMAIN_ID (the simulation's is 42) and must not set
# ROS_LOCALHOST_ONLY=1. On WSL2, use mirrored networking: docs/simulation/BOOTSTRAP.md.

set -euo pipefail

export_only=0
if [[ "${1:-}" == "--export" ]]; then
    export_only=1
    shift
fi
if [[ $# -eq 0 ]]; then
    sed -n '2,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' >&2
    exit 2
fi

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
state_dir="${XDG_STATE_HOME:-${HOME}/.local/state}/sentry_sim"
profile="${state_dir}/fastdds_peers.xml"
mkdir -p "${state_dir}"

locators=""
for peer in "$@"; do
    if [[ ! "${peer}" =~ ^[0-9]{1,3}(\.[0-9]{1,3}){3}$ ]]; then
        echo "Not an IPv4 address: ${peer}" >&2
        exit 2
    fi
    locators+="          <locator><udpv4><address>${peer}</address></udpv4></locator>"$'\n'
done
python3 - "${repo_root}/config/dds/fastdds_peers.xml.in" "${profile}" "${locators%$'\n'}" <<'PY'
import sys
template, output, locators = sys.argv[1:]
with open(template, encoding='utf-8') as f:
    text = f.read().replace('@PEER_LOCATORS@', locators)
with open(output, 'w', encoding='utf-8') as f:
    f.write(text)
PY

domain="${ODIN1_SIM_ROS_DOMAIN_ID:-42}"
if [[ "${export_only}" -eq 1 ]]; then
    printf 'export FASTRTPS_DEFAULT_PROFILES_FILE=%q\nexport ROS_DOMAIN_ID=%q\nunset ROS_LOCALHOST_ONLY\n' \
        "${profile}" "${domain}"
else
    echo "Wrote ${profile} (peers: $*)."
    echo "In each shell that runs ROS 2 nodes for the simulation:"
    echo "  export FASTRTPS_DEFAULT_PROFILES_FILE=${profile}"
    echo "  export ROS_DOMAIN_ID=${domain}"
    echo "  unset ROS_LOCALHOST_ONLY"
    echo "Then ros2 daemon stop, so the CLI picks up the new profile."
fi
