#!/usr/bin/env bash

set -uo pipefail

usage() {
    cat <<'EOF'
Usage: ./scripts/preflight.sh [--probe-odin]

Checks an ARM64 NVIDIA Jetson, Docker/NVIDIA runtime, ROS workspace, driver
pin and patch, GPU devices, Odin USB connection, USB speed, permissions, local
RViz display, and staged firmware archives. Models without completed project
hardware tests continue with a compatibility warning.

Options:
  --probe-odin  Briefly open the Odin in odometry mode and verify its handshake.
                This never changes or upgrades firmware.
EOF
}

probe_odin=0
case "${1:-}" in
    "") ;;
    --probe-odin) probe_odin=1 ;;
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

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
expected_driver_revision="6f993ccc4ccad9395bfc68bc3235f993d83c4fe6"
expected_driver_sdk_sha256="4e31dcf09afcd0c0028e3f424182195dad4fb1f5d631e1f7e6d066eabb344724"
firmware_dir="${repo_root}/runtime/firmware"
failures=0
warnings=0
docker_ready=0
odin_connected=0
docker_command=(docker)
probe_log=""

cleanup() {
    if [[ -n "${probe_log}" && -e "${probe_log}" ]]; then
        rm -- "${probe_log}"
    fi
}
trap cleanup EXIT

pass() {
    printf '[PASS] %s\n' "$1"
}

fail() {
    printf '[FAIL] %s\n' "$1"
    failures=$((failures + 1))
}

warn() {
    printf '[WARN] %s\n' "$1"
    warnings=$((warnings + 1))
}

info() {
    printf '[INFO] %s\n' "$1"
}

heading() {
    printf '\n== %s ==\n' "$1"
}

heading "Jetson host"

architecture="$(uname -m)"
if [[ "${architecture}" == "aarch64" ]]; then
    pass "Host architecture is aarch64"
else
    fail "Host architecture is ${architecture}; the Jetson target requires aarch64"
fi

jetson_model=""
if [[ -r /proc/device-tree/model ]]; then
    jetson_model="$(tr -d '\0' </proc/device-tree/model)"
fi
case "${jetson_model}" in
    *"Jetson Orin Nano"*)
        pass "Detected reference Jetson model: ${jetson_model}"
        ;;
    *"Jetson AGX Xavier"*|*"Jetson Xavier NX"*|*"Jetson AGX Orin"*|*"Jetson Orin NX"*)
        pass "Detected recognized NVIDIA Jetson platform: ${jetson_model}"
        warn "This Jetson model has not completed the project hardware test sequence"
        ;;
    *"Jetson"*)
        pass "Detected NVIDIA Jetson platform: ${jetson_model}"
        warn "This Jetson model is not in the project's known compatibility list"
        ;;
    "")
        fail "Could not read the Jetson model"
        ;;
    *)
        fail "Detected a non-Jetson model: ${jetson_model}"
        ;;
esac

if [[ -r /etc/os-release ]]; then
    # shellcheck disable=SC1091
    source /etc/os-release
    info "Host operating system: ${PRETTY_NAME:-unknown}"
fi

available_kib="$(df -Pk "${repo_root}" | awk 'NR == 2 {print $4}')"
if [[ "${available_kib}" =~ ^[0-9]+$ ]] && (( available_kib >= 10485760 )); then
    pass "At least 10 GiB of repository disk space is available"
else
    warn "Less than 10 GiB of repository disk space is available"
fi

heading "Docker and NVIDIA runtime"

if ! command -v docker >/dev/null 2>&1; then
    fail "Docker is not installed or is not on PATH"
elif docker info >/dev/null 2>&1; then
    docker_ready=1
    pass "Docker daemon is accessible as the current user"
elif sudo docker info >/dev/null 2>&1; then
    docker_command=(sudo docker)
    docker_ready=1
    pass "Docker daemon is accessible through sudo"
else
    fail "Docker is installed, but its daemon is not accessible"
fi

if (( docker_ready )); then
    if "${docker_command[@]}" compose version >/dev/null 2>&1; then
        pass "Docker Compose is available"
    else
        fail "Docker Compose is unavailable"
    fi

    if "${docker_command[@]}" info --format '{{json .Runtimes}}' 2>/dev/null \
        | grep -q '"nvidia"'; then
        pass "Docker has the NVIDIA runtime"
    else
        fail "Docker does not report an NVIDIA runtime"
    fi

    if "${docker_command[@]}" compose -f "${repo_root}/compose.yaml" \
        config --quiet >/dev/null 2>&1; then
        pass "compose.yaml is valid"
    else
        fail "compose.yaml is invalid"
    fi

    if "${docker_command[@]}" image inspect robomaster-nav:humble-dev \
        >/dev/null 2>&1; then
        pass "ROS image robomaster-nav:humble-dev exists"

        image_uid_gid="$("${docker_command[@]}" run --rm --entrypoint bash \
            robomaster-nav:humble-dev -lc \
            'printf "%s:%s" "$(id -u ros)" "$(id -g ros)"' 2>/dev/null)"
        if [[ "${image_uid_gid}" == "$(id -u):$(id -g)" ]]; then
            pass "Container user matches host UID:GID ${image_uid_gid}"
        else
            fail "Container UID:GID ${image_uid_gid:-unknown} does not match host $(id -u):$(id -g)"
        fi
    else
        fail "ROS image is missing; run ./scripts/setup.sh"
    fi
fi

if command -v nvidia-ctk >/dev/null 2>&1; then
    pass "NVIDIA Container Toolkit CLI is installed"
else
    fail "nvidia-ctk is missing"
fi

for gpu_device in /dev/nvhost-ctrl-gpu /dev/nvmap; do
    if [[ -c "${gpu_device}" ]]; then
        pass "GPU device exists: ${gpu_device}"
    else
        fail "GPU device is missing: ${gpu_device}"
    fi
done

heading "ROS workspace"

if [[ -f "${repo_root}/ros_ws/install/setup.bash" ]]; then
    pass "ROS workspace has an install environment"
else
    fail "ROS workspace is not built; run ./scripts/setup.sh"
fi

driver_dir="${repo_root}/ros_ws/src/odin_ros_driver"
driver_patch="${repo_root}/ros_ws/patches/odin_ros_driver/0001-honor-ros2-config-file.patch"
if [[ -d "${driver_dir}/.git" ]]; then
    driver_revision="$(git -C "${driver_dir}" rev-parse HEAD 2>/dev/null)"
    if [[ "${driver_revision}" == "${expected_driver_revision}" ]]; then
        pass "Odin driver is pinned to ${expected_driver_revision:0:12}"
    else
        fail "Odin driver revision is ${driver_revision:-unknown}, not the project pin"
    fi

    driver_sdk="${driver_dir}/lib/liblydHostApi_arm.a"
    if [[ -f "${driver_sdk}" ]] \
        && [[ "$(sha256sum "${driver_sdk}" | awk '{print $1}')" \
            == "${expected_driver_sdk_sha256}" ]]; then
        pass "Odin ARM host SDK checksum matches the project pin"
    else
        fail "Odin ARM host SDK checksum does not match the project pin"
    fi

    if git -C "${driver_dir}" apply --unidiff-zero --reverse --check \
        "${driver_patch}" >/dev/null 2>&1; then
        pass "Required Odin config-file patch is applied"
    else
        fail "Required Odin config-file patch is not applied"
    fi
else
    fail "Pinned Odin driver checkout is missing; run ./scripts/setup.sh"
fi

if (( docker_ready )) \
    && [[ -f "${repo_root}/ros_ws/install/setup.bash" ]] \
    && "${docker_command[@]}" compose -f "${repo_root}/compose.yaml" \
        run --rm ros bash -lc \
        'source /opt/ros/humble/setup.bash &&
        source /workspace/ros_ws/install/setup.bash &&
        test "${ROS_DISTRO}" = humble &&
        ros2 pkg prefix ultraviolet_odin1_nav >/dev/null &&
        ros2 pkg prefix rm_decision_interfaces >/dev/null &&
        ros2 pkg prefix ultraviolet_referee_sim >/dev/null &&
        ros2 pkg prefix ultraviolet_mission_manager >/dev/null &&
        test -c /dev/nvhost-ctrl-gpu &&
        test -c /dev/nvmap' >/dev/null 2>&1; then
    pass "ROS 2 Humble, project packages, and GPU injection work in Compose"
elif (( docker_ready )); then
    fail "The Compose ROS environment did not pass its smoke test"
fi

if [[ -n "$(git -C "${repo_root}" status --porcelain --untracked-files=no)" ]]; then
    warn "Tracked repository files have uncommitted changes"
else
    pass "Tracked repository files are clean"
fi

heading "Odin1 USB hardware"

installed_rule="/etc/udev/rules.d/99-odin-usb.rules"
source_rule="${repo_root}/docker/99-odin-usb.rules"
if [[ -f "${installed_rule}" ]] && cmp -s "${source_rule}" "${installed_rule}"; then
    pass "Installed Odin1 udev rule matches the repository"
else
    fail "Odin1 udev rule is missing or stale; run ./scripts/setup.sh"
fi

odin_sysfs=""
shopt -s nullglob
for usb_device in /sys/bus/usb/devices/*; do
    if [[ ! -r "${usb_device}/idVendor" || ! -r "${usb_device}/idProduct" ]]; then
        continue
    fi
    read -r usb_vendor <"${usb_device}/idVendor"
    read -r usb_product <"${usb_device}/idProduct"
    if [[ "${usb_vendor}" == "2207" && "${usb_product}" == "0019" ]]; then
        odin_sysfs="${usb_device}"
        break
    fi
done
shopt -u nullglob

if [[ -n "${odin_sysfs}" ]]; then
    odin_connected=1
    pass "Odin1 USB device 2207:0019 is connected"

    usb_speed="unknown"
    if [[ -r "${odin_sysfs}/speed" ]]; then
        read -r usb_speed <"${odin_sysfs}/speed"
    fi
    if awk -v speed="${usb_speed}" 'BEGIN {exit !(speed + 0 >= 5000)}'; then
        pass "Odin1 negotiated USB speed ${usb_speed} Mb/s"
    else
        fail "Odin1 USB speed is ${usb_speed} Mb/s; USB 3 at 5000 Mb/s or better is required"
    fi

    read -r usb_bus <"${odin_sysfs}/busnum"
    read -r usb_number <"${odin_sysfs}/devnum"
    printf -v usb_bus_padded '%03d' "$((10#${usb_bus}))"
    printf -v usb_number_padded '%03d' "$((10#${usb_number}))"
    usb_node="/dev/bus/usb/${usb_bus_padded}/${usb_number_padded}"
    if [[ -r "${usb_node}" && -w "${usb_node}" ]]; then
        pass "Current user can read and write the Odin1 USB device node"
    else
        fail "Current user cannot read and write ${usb_node}; reconnect after setup"
    fi
else
    fail "Odin1 USB device 2207:0019 is not connected"
fi

heading "Local visualization"

if [[ -z "${DISPLAY:-}" ]]; then
    warn "No DISPLAY is set; headless mapping works, but --visualize will not"
else
    display_number="${DISPLAY#*:}"
    display_number="${display_number%%.*}"
    if [[ -S "/tmp/.X11-unix/X${display_number}" ]] \
        && command -v xhost >/dev/null 2>&1; then
        pass "Local X11 display ${DISPLAY} is ready for RViz"
    else
        fail "DISPLAY=${DISPLAY} does not have a usable X11 socket and xhost"
    fi
fi

heading "Firmware recovery archives"

check_firmware_archive() {
    local filename="$1"
    local expected_sha256="$2"
    local archive="${firmware_dir}/${filename}"
    local actual_sha256

    if [[ ! -f "${archive}" ]]; then
        warn "Firmware archive is not staged: ${filename}"
        return
    fi
    if ! git -C "${repo_root}" check-ignore -q "${archive}"; then
        fail "Firmware archive is not protected by .gitignore: ${filename}"
        return
    fi

    actual_sha256="$(sha256sum "${archive}" | awk '{print $1}')"
    if [[ "${actual_sha256}" == "${expected_sha256}" ]]; then
        pass "Firmware archive checksum matches: ${filename}"
    else
        fail "Firmware archive checksum mismatch: ${filename}"
    fi
}

check_firmware_archive \
    "odin1_firmware_update_pack_0.11.9_20260522.zip" \
    "4c41caeba7291f7ab55fae05a05eb577d9f705abbcdc596575051613680718f1"
check_firmware_archive \
    "odin1_firmware_update_pack_0.13.1_20260709_release.zip" \
    "fa14250093d169b112b225fdd2a73dd401c5126d79597f0c3694df7fa6ff6d9a"

if (( probe_odin )); then
    heading "Active Odin1 handshake"
    if (( ! odin_connected || ! docker_ready )); then
        fail "Active probe cannot run until USB and Docker checks pass"
    elif [[ -n "$("${docker_command[@]}" ps \
        --filter ancestor=robomaster-nav:humble-dev --quiet)" ]]; then
        fail "A project container is already running; stop it before probing the Odin"
    else
        probe_log="$(mktemp)"
        probe_status=0
        "${docker_command[@]}" compose -f "${repo_root}/compose.yaml" run --rm \
            ros bash -lc \
            'source /opt/ros/humble/setup.bash &&
            source /workspace/ros_ws/install/setup.bash &&
            timeout --signal=INT --kill-after=10s 25s \
                ros2 launch ultraviolet_odin1_nav odin1_bringup.launch.py' \
            >"${probe_log}" 2>&1 || probe_status=$?

        if grep -q "Device ready and streams activated" "${probe_log}"; then
            pass "Odin1 completed its driver handshake and activated streams"
            grep -E \
                'ros_driver_version:|kernel_version:|mcu_version:|soc_version:|Daemon_proc_version:|slam_version:|Detected USB version:' \
                "${probe_log}" | sed 's/^/[INFO] /' || true
        else
            fail "Odin1 did not become ready during the 25-second active probe"
            info "Probe process status: ${probe_status}"
            grep -E 'ERROR|Failed|too low|busy' "${probe_log}" \
                | head -n 5 | sed 's/^/[INFO] /' || true
        fi
        rm -- "${probe_log}"
        probe_log=""
    fi
fi

heading "Result"
printf '%d failure(s), %d warning(s)\n' "${failures}" "${warnings}"

if (( failures > 0 )); then
    exit 1
fi

exit 0
