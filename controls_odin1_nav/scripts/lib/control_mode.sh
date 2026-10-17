# shellcheck shell=bash
# Whether "run --control" can take over the terminal for the interactive controller.
#
# Source it; do not run it:
#   source "${repo_root}/scripts/lib/control_mode.sh"
#   reason="$(control_mode_reason "$(interactive_stdin)" "${launch_arguments[@]}")"
#   if [[ -n "${reason}" ]]; then ... fall back to a plain foreground launch ...
#
# The interactive controller owns stdin and redraws a status block, so it only makes sense for a run a
# person is watching. A headless run has no windows, a timed run scores itself and exits, and a piped
# or redirected stdin (a sweep, CI, a script) has no keyboard at all. In those cases run --control
# falls back to the normal foreground launch instead of failing: the run is what matters.

# 1 when stdin is a terminal, else 0.
interactive_stdin() {
    if [[ -t 0 ]]; then echo 1; else echo 0; fi
}

# control_mode_reason INTERACTIVE [LAUNCH_ARGUMENTS...]
# Echoes why the controller cannot take the terminal, or nothing when it can.
control_mode_reason() {
    local interactive="${1:-0}"
    shift || true
    if [[ "${interactive}" != 1 ]]; then
        echo "stdin is not a terminal"
        return 0
    fi
    local argument value
    for argument in "$@"; do
        case "${argument}" in
            headless:=true|headless:=1|headless:=yes|headless:=on)
                echo "headless:=true opens no windows"
                return 0
                ;;
            duration_s:=*)
                value="${argument#duration_s:=}"
                # duration_s 0 means "until Ctrl+C", which is exactly what the controller is for.
                if [[ -n "${value}" && ! "${value}" =~ ^0+(\.0+)?$ ]]; then
                    echo "duration_s:=${value} is a timed run that scores itself and exits"
                    return 0
                fi
                ;;
        esac
    done
}
