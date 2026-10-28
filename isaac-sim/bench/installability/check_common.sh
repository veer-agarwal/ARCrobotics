# Shared probes for the gate-1 installability checks. Sourced, not run.
# Read-only: nothing here installs, builds or changes the machine.

probe() {  # probe KEY COMMAND...  -> prints KEY=<first line of output, or "missing">
    local key="$1"; shift
    local out
    out="$("$@" 2>/dev/null | head -n 1)" || true
    printf '%s=%s\n' "${key}" "${out:-missing}"
}

platform_report() {
    probe arch uname -m
    probe kernel uname -r
    probe os bash -c '. /etc/os-release && echo "$PRETTY_NAME"'
    probe l4t bash -c 'head -n 1 /etc/nv_tegra_release'
    probe jetpack bash -c "apt-cache show nvidia-jetpack 2>/dev/null | awk '/^Version/{print \$2; exit}'"
    probe cuda bash -c "nvcc --version | tail -n 1 || cat /usr/local/cuda/version.json"
    probe gpu bash -c "nvidia-smi --query-gpu=name,driver_version --format=csv,noheader || echo tegra-integrated"
    probe vulkan bash -c "vulkaninfo --summary | grep -m1 -E 'deviceName|apiVersion'"
    probe python3 python3 --version
    probe pip bash -c 'python3 -m pip --version'
    probe docker docker --version
    probe docker_access bash -c 'docker info >/dev/null && echo yes || echo needs-sudo'
    probe nvidia_runtime bash -c "docker info 2>/dev/null | grep -m1 -i 'runtimes.*nvidia' || echo unknown"
    probe ram_total bash -c "awk '/MemTotal/{printf \"%.1f GiB\", \$2/1048576}' /proc/meminfo"
    probe disk_free bash -c "df -h --output=avail . | tail -n 1"
    probe power_mode bash -c 'nvpmodel -q | tail -n 1'
}

# wheel_available PACKAGE[==VERSION]: can pip get a binary wheel for THIS
# machine's platform and Python? Downloads into a temp dir, never installs.
wheel_available() {
    local spec="$1" tmp
    if ! python3 -m pip --version >/dev/null 2>&1; then
        printf 'wheel %s=unknown (no pip on this python)\n' "${spec}"; return
    fi
    tmp="$(mktemp -d)"
    if python3 -m pip download --quiet --no-deps --only-binary=:all: --dest "${tmp}" "${spec}" \
        >/dev/null 2>&1; then
        printf 'wheel %s=available (%s)\n' "${spec}" "$(ls "${tmp}" | head -n 1)"
    else
        printf 'wheel %s=NOT available for this platform/python\n' "${spec}"
    fi
    rm -rf "${tmp}"
}
