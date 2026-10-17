#!/usr/bin/env bash
# Update config/targets.env and print what changed.
#
#   ./scripts/set_targets.sh AGX_JETPACK=6.2 NANO_JETPACK=6.2 ARENA_VARIANT=arc_arena
#
# Only keys that already exist in targets.env are accepted, so a typo cannot
# add a setting that nothing reads. Comments and ordering are preserved.

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
targets_file="${repo_root}/config/targets.env"

if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
    sed -n '2,7p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    echo "Keys:"
    grep -E '^[A-Z0-9_]+=' "${targets_file}" | sed 's/^/  /'
    [[ $# -eq 0 ]] && exit 2 || exit 0
fi

declare -A updates=()
for assignment in "$@"; do
    if [[ ! "${assignment}" =~ ^([A-Z0-9_]+)=([^[:space:]\"\']*)$ ]]; then
        echo "Expected KEY=VALUE without spaces or quotes, got: ${assignment}" >&2
        exit 2
    fi
    key="${BASH_REMATCH[1]}"
    value="${BASH_REMATCH[2]}"
    if ! grep -qE "^${key}=" "${targets_file}"; then
        echo "Unknown key ${key}. Existing keys:" >&2
        grep -oE '^[A-Z0-9_]+' "${targets_file}" | sed 's/^/  /' >&2
        exit 2
    fi
    if [[ -z "${value}" ]]; then
        value=UNKNOWN
    fi
    updates["${key}"]="${value}"
done

if [[ -n "${updates[ARENA_VARIANT]:-}" ]]; then
    world="${repo_root}/ros_ws/src/sentry_sim/worlds/${updates[ARENA_VARIANT]}.sdf"
    if [[ ! -f "${world}" ]]; then
        echo "ARENA_VARIANT=${updates[ARENA_VARIANT]} has no world file ${world#"${repo_root}"/}" >&2
        exit 2
    fi
fi

temporary="$(mktemp "${targets_file}.XXXXXX")"
trap 'rm -f "${temporary}"' EXIT
changed=0
while IFS= read -r line || [[ -n "${line}" ]]; do
    if [[ "${line}" =~ ^([A-Z0-9_]+)=(.*)$ && -n "${updates[${BASH_REMATCH[1]}]+set}" ]]; then
        key="${BASH_REMATCH[1]}"
        old="${BASH_REMATCH[2]}"
        new="${updates[${key}]}"
        if [[ "${old}" != "${new}" ]]; then
            printf '%-20s %s -> %s\n' "${key}" "${old}" "${new}"
            changed=1
        else
            printf '%-20s %s (unchanged)\n' "${key}" "${old}"
        fi
        printf '%s=%s\n' "${key}" "${new}" >>"${temporary}"
    else
        printf '%s\n' "${line}" >>"${temporary}"
    fi
done <"${targets_file}"

if [[ "${changed}" -eq 1 ]]; then
    chmod --reference="${targets_file}" "${temporary}"
    mv "${temporary}" "${targets_file}"
    trap - EXIT
    echo "Updated config/targets.env. Rebuild or re-pull: ./bootstrap.sh desktop|jetson"
else
    echo "No changes."
fi
