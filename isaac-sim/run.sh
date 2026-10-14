#!/usr/bin/env bash
# One command for the simulation. Works from any directory.
#
#   ./run.sh                     open the arena with one Sentry
#   ./run.sh --drive still       same, robot holds still
#   ./run.sh --headless --steps 800
#   ./run.sh check               run every check, in this terminal, then exit
#   ./run.sh --help              every simulation option
#
# Run on the workstation. Needs Isaac Sim 6.1.0 at ~/isaacsim, or wherever
# ISAACSIM_ROOT points. Nothing else has to be started first.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAACSIM_ROOT="${ISAACSIM_ROOT:-$HOME/isaacsim}"

if [ ! -x "${ISAACSIM_ROOT}/python.sh" ]; then
    echo "error: no Isaac Sim at ${ISAACSIM_ROOT}" >&2
    echo "install it (see README.md) or set ISAACSIM_ROOT" >&2
    exit 1
fi

cd "${REPO}"

if [ "${1:-}" = "check" ]; then
    failed=0
    step() {
        echo
        echo "=== $1 ==="
        shift
        if "$@"; then echo "--- ok"; else echo "--- FAILED"; failed=1; fi
    }
    step "unit tests" python3 -m unittest discover -s tests/unit -t .
    step "sources match the lock" python3 scripts/check_sources.py
    # Kit prints a great deal while starting. Keep the full log in a file and
    # show only the lines that say whether the simulation worked.
    log="$(mktemp -t arc_isaac_check.XXXXXX.log)"
    echo
    echo "=== simulation: Sentry settles on the floor (about a minute) ==="
    "${ISAACSIM_ROOT}/python.sh" scripts/run_sentry.py --headless --steps 400 \
        > "${log}" 2>&1 || true
    grep -E '^(---|arena|sentry|camera|drive|physics|settled|t=|stopped)|Traceback' \
        "${log}" || true
    if grep -q 'settled by t=2 s at z = 0.0120 m' "${log}"; then
        echo "--- ok"; rm -f "${log}"
    else
        echo "--- FAILED (full log: ${log})"; failed=1
    fi
    echo
    if [ "${failed}" -eq 0 ]; then echo "ALL CHECKS PASSED"; else echo "CHECKS FAILED"; fi
    exit "${failed}"
fi

exec "${ISAACSIM_ROOT}/python.sh" scripts/run_sentry.py "$@"
