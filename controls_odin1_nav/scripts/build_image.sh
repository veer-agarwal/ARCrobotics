#!/usr/bin/env bash
# Build the runtime simulation image (docker/Dockerfile.sim, target "runtime").
#
#   ./scripts/build_image.sh --load
#       Build for this machine's architecture and load it as robomaster-nav:humble-sim-runtime.
#       bootstrap.sh calls this when no published digest is pinned.
#
#   ./scripts/build_image.sh --push
#       Build linux/amd64 + linux/arm64 as one multi-arch image, push it to SIM_IMAGE, and
#       pin the resulting digest in config/targets.env (SIM_IMAGE_DIGEST). On an x86 PC the
#       arm64 half is emulated with QEMU and compiles ros_gz from source (slow, about 1-2 h).
#
#   ./scripts/build_image.sh --push --platforms linux/arm64     (on a Jetson, native and faster)
#   ./scripts/build_image.sh --push --platforms linux/amd64     (on the PC)
#   ./scripts/build_image.sh --combine
#       Single-platform pushes are tagged <tag>-arm64 / <tag>-amd64; --combine joins them into the
#       multi-arch <tag> and pins its digest.
#
# Options: --tag TAG (default: humble-harmonic-<git short sha>)
# Requires docker buildx. Pushing requires docker login to the registry (BOOTSTRAP.md, Registry).

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/targets.sh
source "${repo_root}/scripts/lib/targets.sh"
targets_load

action=""
platforms="linux/amd64,linux/arm64"
tag="humble-harmonic-$(git -C "${repo_root}" rev-parse --short HEAD 2>/dev/null || echo local)"
while [[ $# -gt 0 ]]; do
    case "$1" in
        --load|--push|--combine) action="${1#--}" ;;
        --platforms) platforms="${2:?--platforms needs a value}"; shift ;;
        --tag) tag="${2:?--tag needs a value}"; shift ;;
        -h|--help) sed -n '2,23p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "Unknown argument: $1" >&2; exit 2 ;;
    esac
    shift
done
if [[ -z "${action}" ]]; then
    echo "Choose --load, --push or --combine (see --help)." >&2
    exit 2
fi

docker_command=(docker)
if ! docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
fi
if ! "${docker_command[@]}" buildx version >/dev/null 2>&1; then
    echo "docker buildx is required (sudo apt install docker-buildx-plugin)." >&2
    exit 1
fi

# The published image runs as any host UID (compose.sim.yaml sets user:), so the
# baked-in user ID only needs to be a valid default.
build_args=(
    --build-arg "SIM_BASE_IMAGE=${SIM_BASE_IMAGE}"
    --build-arg "ROS_GZ_VERSION=${ROS_GZ_VERSION}"
    --build-arg USER_UID=1000
    --build-arg USER_GID=1000
)
common=(--file "${repo_root}/docker/Dockerfile.sim" --target runtime "${build_args[@]}")

pin_digest() {
    local reference="$1" digest
    digest="$("${docker_command[@]}" buildx imagetools inspect "${reference}" \
        --format '{{json .Manifest}}' | python3 -c 'import json, sys; print(json.load(sys.stdin)["digest"])')"
    "${repo_root}/scripts/set_targets.sh" "SIM_IMAGE_DIGEST=${digest}"
    echo "Pinned ${SIM_IMAGE}@${digest}"
}

case "${action}" in
    load)
        "${docker_command[@]}" buildx build "${common[@]}" --load \
            --tag robomaster-nav:humble-sim-runtime "${repo_root}"
        ;;
    push)
        IFS=, read -r -a platform_list <<<"${platforms}"
        reference="${SIM_IMAGE}:${tag}"
        if [[ ${#platform_list[@]} -eq 1 ]]; then
            reference="${reference}-${platform_list[0]#linux/}"
        fi
        # Multi-platform builds need the docker-container driver.
        builder=sentry-sim-builder
        if ! "${docker_command[@]}" buildx inspect "${builder}" >/dev/null 2>&1; then
            "${docker_command[@]}" buildx create --name "${builder}" --driver docker-container >/dev/null
        fi
        targets_detect_platform
        host_platform="linux/${HOST_ARCH}"
        for platform in "${platform_list[@]}"; do
            if [[ "${platform}" != "${host_platform}" && "${platform}" == linux/arm64 \
                && ! -e /proc/sys/fs/binfmt_misc/qemu-aarch64 ]]; then
                echo "Emulating arm64 needs QEMU binfmt handlers. Install them once with:" >&2
                echo "  docker run --privileged --rm tonistiigi/binfmt --install arm64" >&2
                exit 1
            fi
        done
        echo "Building ${platforms} -> ${reference}"
        "${docker_command[@]}" buildx build --builder "${builder}" "${common[@]}" \
            --platform "${platforms}" --tag "${reference}" --push "${repo_root}"
        if [[ ${#platform_list[@]} -gt 1 ]]; then
            pin_digest "${reference}"
        else
            echo "Pushed ${reference}. Push the other architecture, then run --combine --tag ${tag}."
        fi
        ;;
    combine)
        reference="${SIM_IMAGE}:${tag}"
        "${docker_command[@]}" buildx imagetools create --tag "${reference}" \
            "${reference}-amd64" "${reference}-arm64"
        pin_digest "${reference}"
        ;;
esac
