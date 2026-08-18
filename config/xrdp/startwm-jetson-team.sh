#!/bin/sh

set -e

# XRDP sources /etc/X11/Xsession with /bin/sh by default. NVIDIA's Jetson
# desktop initialization file uses Bash syntax, so it cannot be sourced by
# that path. Start a separate XFCE session instead. Do not modify NVIDIA's
# physical GNOME desktop or the user's ~/.xsessionrc.

session_log="${HOME}/.xrdp-session.log"
exec >"${session_log}" 2>&1

echo "Starting XFCE for XRDP on display ${DISPLAY:-unknown}"

unset DBUS_SESSION_BUS_ADDRESS
unset WAYLAND_DISPLAY

export XDG_CURRENT_DESKTOP=XFCE
export XDG_SESSION_DESKTOP=xfce
export XDG_CONFIG_DIRS=/etc/xdg/xdg-xubuntu:/etc/xdg
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin

exec /usr/bin/dbus-run-session -- /usr/bin/startxfce4
