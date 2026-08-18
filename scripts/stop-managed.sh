#!/usr/bin/env bash

set -euo pipefail

mode="${ODIN_NAV_MODE:-disabled}"
case "${mode}" in
    mapping) container_name="ultraviolet-odin1-mapping" ;;
    localization) container_name="ultraviolet-odin1-localization" ;;
    planning) container_name="ultraviolet-odin1-planning" ;;
    navigation) container_name="ultraviolet-odin1-navigation" ;;
    odometry) container_name="ultraviolet-odin1-odometry" ;;
    disabled) exit 0 ;;
    *)
        echo "Cannot stop unsupported managed mode: ${mode}"
        exit 2
        ;;
esac

if ! docker container inspect "${container_name}" >/dev/null 2>&1; then
    exit 0
fi

echo "Stopping managed Odin1 container: ${container_name}"
docker kill --signal=SIGINT "${container_name}" >/dev/null 2>&1 || true

for _ in {1..40}; do
    if ! docker container inspect "${container_name}" >/dev/null 2>&1; then
        exit 0
    fi
    if [[ "$(docker container inspect --format '{{.State.Running}}' \
        "${container_name}" 2>/dev/null || true)" != "true" ]]; then
        exit 0
    fi
    sleep 1
done

echo "The container did not exit after SIGINT; sending Docker's stop signal."
docker stop --time 10 "${container_name}" >/dev/null 2>&1 || true
