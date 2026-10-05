# shellcheck shell=bash
# X11 access for the simulation containers, which run as the host user and draw on the host display.
#
# Source it; do not run it:
#   source "${repo_root}/scripts/lib/display.sh"
#   if ! display_access_open; then xhost "+SI:localuser:$(id -un)"; fi
#
# display_access_open succeeds when the X server already accepts local clients, so no xhost grant is
# needed. WSLg (WSL2) runs its X server with access control disabled, and rejects the SI:localuser
# form with "BadValue ... X_ChangeHosts"; there, and on any X server with access control disabled,
# nothing is granted.
display_access_open() {
    if [[ -n "${WAYLAND_DISPLAY:-}" && -d /mnt/wslg ]]; then
        return 0
    fi
    command -v xhost >/dev/null 2>&1 && xhost 2>/dev/null | grep -q '^access control disabled'
}
