#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mode="${ODIN_NAV_MODE:-disabled}"
profile="${ODIN_NAV_PROFILE:-}"
foxglove="${ODIN_NAV_FOXGLOVE:-false}"
enable_chassis="${ODIN_NAV_ENABLE_CHASSIS:-false}"
check_only=0

usage() {
    cat <<'EOF'
Usage: ./scripts/run-managed.sh [--check]

This is the internal systemd entry point. Configure it with odin-service.sh.
--check validates the environment without starting Docker or an Odin1 mode.
EOF
}

case "${1:-}" in
    "") ;;
    --check) check_only=1 ;;
    -h|--help)
        usage
        exit 0
        ;;
    *)
        usage
        exit 2
        ;;
esac
if [[ $# -gt 1 ]]; then
    usage
    exit 2
fi

case "${foxglove}" in
    true|false) ;;
    *)
        echo "ODIN_NAV_FOXGLOVE must be true or false."
        exit 2
        ;;
esac
case "${enable_chassis}" in
    true|false) ;;
    *)
        echo "ODIN_NAV_ENABLE_CHASSIS must be true or false."
        exit 2
        ;;
esac

arguments=()
case "${mode}" in
    disabled)
        echo "The Odin1 systemd launcher is not configured."
        echo "Run ./scripts/odin-service.sh configure MODE [PROFILE] first."
        exit 64
        ;;
    odometry)
        if [[ -n "${profile}" ]]; then
            echo "Odometry mode does not accept a deployment profile."
            exit 2
        fi
        if [[ "${foxglove}" == "true" ]]; then
            echo "Odometry mode does not support Foxglove."
            exit 2
        fi
        if [[ "${enable_chassis}" == "true" ]]; then
            echo "Odometry mode does not support chassis output."
            exit 2
        fi
        arguments=(odometry)
        ;;
    mapping|localization|planning|navigation)
        if [[ -z "${profile}" ]]; then
            echo "${mode} mode requires ODIN_NAV_PROFILE."
            exit 2
        fi
        if [[ ! "${profile}" =~ ^[A-Za-z0-9._/-]+$ ]] \
            || [[ "${profile}" == /* ]]; then
            echo "ODIN_NAV_PROFILE must be a simple repository-relative path."
            exit 2
        fi
        if ! profile_path="$(realpath -- "${repo_root}/${profile}" 2>/dev/null)"; then
            echo "Deployment profile is missing: ${repo_root}/${profile}"
            exit 1
        fi
        case "${profile_path}" in
            "${repo_root}/"*) ;;
            *)
                echo "ODIN_NAV_PROFILE escapes the repository."
                exit 2
                ;;
        esac
        if [[ ! -s "${profile_path}" ]]; then
            echo "Deployment profile is missing or empty: ${profile_path}"
            exit 1
        fi
        arguments=("${mode}" "${profile}")
        if [[ "${foxglove}" == "true" ]]; then
            arguments+=(--foxglove)
        fi
        if [[ "${enable_chassis}" == "true" ]]; then
            if [[ "${mode}" != "navigation" ]]; then
                echo "Chassis output is valid only in navigation mode."
                exit 2
            fi
            arguments+=(--enable-chassis)
        fi
        ;;
    *)
        echo "Unsupported ODIN_NAV_MODE: ${mode}"
        exit 2
        ;;
esac

if (( check_only )); then
    echo "Managed launcher configuration is valid."
    echo "Mode: ${mode}"
    if [[ -n "${profile}" ]]; then
        echo "Profile: ${profile}"
    fi
    echo "Foxglove: ${foxglove}"
    echo "Chassis output: ${enable_chassis}"
    exit 0
fi

echo "Starting managed Odin1 mode: ${mode}"
exec "${repo_root}/scripts/run.sh" "${arguments[@]}"
