# shellcheck shell=bash
# Shared helpers for the simulation tooling: load config/targets.env, detect the
# host platform, and make every version-dependent decision in one place.
#
# Source it; do not run it:
#   source "${repo_root}/scripts/lib/targets.sh"
#   targets_load
#   targets_detect_platform
#
# Every decision that depends on the JetPack / L4T release is a numbered branch
# marked "DECISION Dn" below. Until the Jetson values in targets.env are filled
# in and checked on hardware, the Jetson branches are designed, not verified.

targets_repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
targets_file="${targets_repo_root}/config/targets.env"

targets_warn() { printf 'WARNING: %s\n' "$*" >&2; }
targets_info() { printf '%s\n' "$*"; }

# Export every KEY=VALUE in config/targets.env.
targets_load() {
    if [[ ! -f "${targets_file}" ]]; then
        echo "Missing ${targets_file}" >&2
        return 1
    fi
    set -a
    # shellcheck disable=SC1090
    source "${targets_file}"
    set +a
}

targets_is_known() {
    [[ -n "${1:-}" && "${1}" != "UNKNOWN" ]]
}

# Sets: HOST_ARCH (amd64|arm64), HOST_KIND (jetson|wsl|linux),
#       HOST_L4T (e.g. 36.4.3, or empty), HOST_L4T_MAJOR, HOST_JETPACK (or empty),
#       HOST_JETSON_MODEL (or empty), HOST_UBUNTU.
targets_detect_platform() {
    case "$(uname -m)" in
        x86_64) HOST_ARCH=amd64 ;;
        aarch64|arm64) HOST_ARCH=arm64 ;;
        *) HOST_ARCH="$(uname -m)" ;;
    esac
    HOST_KIND=linux
    HOST_L4T=""
    HOST_L4T_MAJOR=""
    HOST_JETPACK=""
    HOST_JETSON_MODEL=""
    HOST_UBUNTU="$(lsb_release -rs 2>/dev/null || sed -n 's/^VERSION_ID="\(.*\)"/\1/p' /etc/os-release)"

    if grep -qi microsoft /proc/version 2>/dev/null; then
        HOST_KIND=wsl
    elif [[ -f /etc/nv_tegra_release ]]; then
        HOST_KIND=jetson
        # First line looks like: "# R36 (release), REVISION: 4.3, GCID: ..."
        local line major revision
        line="$(head -n 1 /etc/nv_tegra_release)"
        major="$(sed -n 's/^# R\([0-9]\+\).*/\1/p' <<<"${line}")"
        revision="$(sed -n 's/.*REVISION: \([0-9.]\+\).*/\1/p' <<<"${line}")"
        if [[ -n "${major}" && -n "${revision}" ]]; then
            HOST_L4T="${major}.${revision}"
            HOST_L4T_MAJOR="${major}"
        fi
        HOST_JETPACK="$(dpkg-query -W -f='${Version}' nvidia-jetpack 2>/dev/null | cut -d- -f1 || true)"
        HOST_JETSON_MODEL="$(tr -d '\0' </proc/device-tree/model 2>/dev/null || true)"
    fi
    export HOST_ARCH HOST_KIND HOST_L4T HOST_L4T_MAJOR HOST_JETPACK HOST_JETSON_MODEL HOST_UBUNTU
}

# Which targets.env prefix (AGX or NANO) describes this Jetson, from its model string.
targets_jetson_role() {
    case "${HOST_JETSON_MODEL}" in
        *"AGX Orin"*) echo AGX ;;
        *"Orin Nano"*|*"Orin NX"*) echo NANO ;;
        *) echo "" ;;
    esac
}

# Warn (never fail) when the detected Jetson disagrees with targets.env.
targets_check_jetson_matches() {
    [[ "${HOST_KIND}" == jetson ]] || return 0
    local role expected_l4t expected_jp
    role="$(targets_jetson_role)"
    if [[ -z "${role}" ]]; then
        targets_warn "Unrecognised Jetson model '${HOST_JETSON_MODEL}'; skipping the targets.env comparison."
        return 0
    fi
    expected_l4t="$(eval "echo \${${role}_L4T:-UNKNOWN}")"
    expected_jp="$(eval "echo \${${role}_JETPACK:-UNKNOWN}")"
    if ! targets_is_known "${expected_l4t}"; then
        targets_warn "${role}_L4T is UNKNOWN in config/targets.env. Detected L4T ${HOST_L4T:-?}." \
            "Record it with: ./scripts/set_targets.sh ${role}_L4T=${HOST_L4T:-?} ${role}_JETPACK=${HOST_JETPACK:-?}"
    elif [[ "${expected_l4t}" != "${HOST_L4T}" ]]; then
        targets_warn "config/targets.env says ${role}_L4T=${expected_l4t}, but this Jetson runs L4T ${HOST_L4T}."
    fi
    if targets_is_known "${expected_jp}" && [[ -n "${HOST_JETPACK}" && "${expected_jp}" != "${HOST_JETPACK}" ]]; then
        targets_warn "config/targets.env says ${role}_JETPACK=${expected_jp}, but nvidia-jetpack is ${HOST_JETPACK}."
    fi
}

# DECISION D1 - host OS and how ROS runs, by L4T major release.
#   L4T 36 (JetPack 6.x): Ubuntu 22.04 host. ROS 2 Humble could run natively,
#     but the container keeps every machine identical.
#   L4T 38 or newer (JetPack 7.x): Ubuntu 24.04 host. Humble has no native
#     packages there, so the Humble container is mandatory.
#   Other: unsupported; warn and continue with the container.
targets_explain_host_os() {
    [[ "${HOST_KIND}" == jetson ]] || return 0
    case "${HOST_L4T_MAJOR}" in
        36) targets_info "L4T ${HOST_L4T}: Ubuntu 22.04 host; the sim runs in the Humble container." ;;
        3[89]|4[0-9]) targets_info "L4T ${HOST_L4T}: Ubuntu 24.04 host; Humble runs only in the container." ;;
        *) targets_warn "L4T '${HOST_L4T}' is outside the releases this tooling was designed for (36, 38+)." ;;
    esac
}

# DECISION D3 - Jetson base image fallback. The default image uses the generic
# multi-arch SIM_BASE_IMAGE; the NVIDIA runtime mounts the L4T GPU libraries
# into it. Only if that cannot render the GPU lidar does the arm64 image need
# an L4T base. That base is arm64-only and tied to one L4T release, so then
# each Jetson with a different L4T release needs its own image (DECISION D4).
#   L4T 36: derive "${L4T_BASE_IMAGE_REPO}:r<major>.<minor>.0" unless
#           L4T_BASE_IMAGE is set. NGC lists only some minors; check the tag exists.
#   L4T 38 or newer: NVIDIA ships no l4t-jetpack image; keep SIM_BASE_IMAGE.
targets_l4t_base_image() {
    if targets_is_known "${L4T_BASE_IMAGE:-}"; then
        echo "${L4T_BASE_IMAGE}"
        return 0
    fi
    case "${HOST_L4T_MAJOR}" in
        36)
            local minor
            minor="$(cut -d. -f2 <<<"${HOST_L4T}")"
            echo "${L4T_BASE_IMAGE_REPO}:r${HOST_L4T_MAJOR}.${minor}.0"
            ;;
        *) echo "" ;;
    esac
}

# DECISION D2 - how the container reaches the GPU. This is detected from the
# installed Docker / NVIDIA Container Toolkit, not from the version number,
# because the same JetPack can be set up either way.
#   runtime: the "nvidia" Docker runtime is registered. On L4T 36 it mounts the
#            host L4T libraries listed in /etc/nvidia-container-runtime/host-files-for-container.d
#            (CSV mode); on newer toolkits it may run in CDI mode behind the same name.
#   cdi:     no runtime, but CDI specs exist (typical for L4T 38+ set up with
#            "nvidia-ctk cdi generate"). Uses devices: nvidia.com/gpu=all.
#   wsl:     WSL2. CUDA comes through /dev/dxg; OpenGL uses Mesa's d3d12 driver
#            with the WSLg mounts. The nvidia runtime is not used for rendering.
#   none:    no GPU access. The GPU lidar falls back to software rendering
#            (slow) or fails; the smoke test reports the resulting rates.
# Sets SIM_GPU_MODE and SIM_GPU_COMPOSE_FILE (empty for none).
targets_detect_gpu_mode() {
    local docker_cmd=("$@")
    SIM_GPU_MODE=none
    if [[ "${HOST_KIND}" == wsl ]]; then
        if [[ -e /dev/dxg ]]; then
            SIM_GPU_MODE=wsl
        fi
    elif "${docker_cmd[@]}" info --format '{{json .Runtimes}}' 2>/dev/null | grep -q '"nvidia"'; then
        SIM_GPU_MODE=runtime
    elif command -v nvidia-ctk >/dev/null 2>&1 \
        && nvidia-ctk cdi list 2>/dev/null | grep -q 'nvidia.com/gpu'; then
        SIM_GPU_MODE=cdi
    fi
    case "${SIM_GPU_MODE}" in
        none) SIM_GPU_COMPOSE_FILE="" ;;
        *) SIM_GPU_COMPOSE_FILE="${targets_repo_root}/docker/compose.sim.gpu-${SIM_GPU_MODE}.yaml" ;;
    esac
    export SIM_GPU_MODE SIM_GPU_COMPOSE_FILE
}

# DECISION D5 - ros_gz on arm64. OSRF publishes ros-humble-ros-gzharmonic only
# for amd64, so docker/Dockerfile.sim builds ROS_GZ_VERSION from source on arm64.
# If an arm64 binary appears, switch that branch in Dockerfile.sim to apt.
# Nothing to decide at run time; documented here so the list is complete.

# The image reference bootstrap.sh runs: the pinned registry digest when known,
# otherwise the locally built tag.
targets_sim_image_ref() {
    if targets_is_known "${SIM_IMAGE_DIGEST:-}"; then
        echo "${SIM_IMAGE}@${SIM_IMAGE_DIGEST}"
    else
        echo "robomaster-nav:humble-sim-runtime"
    fi
}

targets_print_summary() {
    targets_info "Platform: ${HOST_KIND} ${HOST_ARCH}, Ubuntu ${HOST_UBUNTU:-?}"
    if [[ "${HOST_KIND}" == jetson ]]; then
        targets_info "Jetson:   ${HOST_JETSON_MODEL:-?}, L4T ${HOST_L4T:-?}, JetPack ${HOST_JETPACK:-?}"
    fi
    targets_info "Targets:  ROS ${ROS_DISTRO}, Gazebo ${GZ_VERSION}, ros_gz ${ROS_GZ_VERSION}, arena ${ARENA_VARIANT}"
}
