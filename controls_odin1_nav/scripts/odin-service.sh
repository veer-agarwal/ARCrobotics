#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
service_name="odin1-nav.service"
environment_dir="/etc/odin1-nav"
environment_target="${environment_dir}/launcher.env"

usage() {
    cat <<'EOF'
Usage:
  ./scripts/odin-service.sh configure mapping PROFILE [--foxglove]
  ./scripts/odin-service.sh configure localization PROFILE [--foxglove]
  ./scripts/odin-service.sh configure planning PROFILE [--foxglove]
  ./scripts/odin-service.sh configure navigation PROFILE [--foxglove] [--enable-chassis]
  ./scripts/odin-service.sh configure odometry
  ./scripts/odin-service.sh clear
  ./scripts/odin-service.sh start|stop|restart|status|show|logs

Configuration does not start or restart the service. The service must be
inactive before configure or clear. The logs command follows the journal.
EOF
}

require_installation() {
    if [[ ! -f "/etc/systemd/system/${service_name}" ]] \
        || [[ ! -f "${environment_target}" ]]; then
        echo "The Odin1 service is not installed."
        echo "Run ./scripts/setup-systemd-launcher.sh first."
        exit 1
    fi
}

require_inactive() {
    if systemctl is-active --quiet "${service_name}"; then
        echo "Stop ${service_name} before changing its configuration."
        exit 1
    fi
}

write_configuration() {
    local mode="$1"
    local profile="$2"
    local foxglove="$3"
    local enable_chassis="$4"
    local temporary

    temporary="$(mktemp)"
    trap 'rm -f -- "${temporary}"' RETURN
    {
        echo "# Managed by scripts/odin-service.sh."
        printf 'ODIN_NAV_MODE=%s\n' "${mode}"
        printf 'ODIN_NAV_PROFILE=%s\n' "${profile}"
        printf 'ODIN_NAV_FOXGLOVE=%s\n' "${foxglove}"
        printf 'ODIN_NAV_ENABLE_CHASSIS=%s\n' "${enable_chassis}"
    } >"${temporary}"
    sudo install --directory --owner=root --group=root --mode=0755 \
        "${environment_dir}"
    sudo install --owner=root --group=root --mode=0644 \
        "${temporary}" "${environment_target}"
    rm -- "${temporary}"
    trap - RETURN
}

install_configuration() {
    local mode="$1"
    local profile="$2"
    local foxglove="$3"
    local enable_chassis="$4"

    ODIN_NAV_MODE="${mode}" \
    ODIN_NAV_PROFILE="${profile}" \
    ODIN_NAV_FOXGLOVE="${foxglove}" \
    ODIN_NAV_ENABLE_CHASSIS="${enable_chassis}" \
        "${repo_root}/scripts/run-managed.sh" --check
    write_configuration "${mode}" "${profile}" "${foxglove}" "${enable_chassis}"
}

command_name="${1:-}"
case "${command_name}" in
    -h|--help)
        usage
        exit 0
        ;;
    configure)
        require_installation
        require_inactive
        mode="${2:-}"
        profile=""
        foxglove=false
        enable_chassis=false
        case "${mode}" in
            odometry)
                if [[ $# -ne 2 ]]; then
                    usage
                    exit 2
                fi
                ;;
            mapping|localization|planning|navigation)
                profile="${3:-}"
                if [[ -z "${profile}" ]]; then
                    usage
                    exit 2
                fi
                shift 3
                for option in "$@"; do
                    case "${option}" in
                        --foxglove) foxglove=true ;;
                        --enable-chassis)
                            if [[ "${mode}" != "navigation" ]]; then
                                echo "--enable-chassis is valid only in navigation mode."
                                exit 2
                            fi
                            enable_chassis=true
                            ;;
                        *)
                            usage
                            exit 2
                            ;;
                    esac
                done
                ;;
            *)
                usage
                exit 2
                ;;
        esac
        install_configuration "${mode}" "${profile}" "${foxglove}" "${enable_chassis}"
        if [[ "${mode}" == "navigation" ]]; then
            echo "Navigation mode can publish /cmd_vel."
            echo "Chassis output: ${enable_chassis}"
        fi
        echo "Configuration installed. The service remains stopped."
        ;;
    clear)
        require_installation
        require_inactive
        write_configuration disabled "" false false
        echo "Configuration cleared. The service remains stopped."
        ;;
    start)
        require_installation
        sudo systemctl start "${service_name}"
        systemctl --no-pager --full status "${service_name}"
        ;;
    stop)
        require_installation
        sudo systemctl stop "${service_name}"
        ;;
    restart)
        require_installation
        sudo systemctl restart "${service_name}"
        systemctl --no-pager --full status "${service_name}"
        ;;
    status)
        require_installation
        exec systemctl --no-pager --full status "${service_name}"
        ;;
    show)
        require_installation
        exec sudo sed -n '/^ODIN_NAV_/p' "${environment_target}"
        ;;
    logs)
        require_installation
        exec sudo journalctl --unit "${service_name}" --follow
        ;;
    *)
        usage
        exit 2
        ;;
esac
