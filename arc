#!/usr/bin/env bash
# The ARC simulator's one command. Works from any directory.
#
#   ./arc bootstrap        once, after cloning
#   ./arc up               start the default world; Ctrl+C stops everything
#   ./arc down             stop it from another terminal
#   ./arc check            run the checks
#   ./arc --help           everything else
#
# Needs Python 3 with PyYAML (Ubuntu: python3-yaml), git, and Docker.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# A repository-local virtualenv wins when present: on macOS the system and
# Homebrew Pythons refuse pip installs, so scripts/setup_macos.sh puts PyYAML
# in .venv/.
PYTHON=python3
if [[ -x "${REPO}/.venv/bin/python3" ]]; then
    PYTHON="${REPO}/.venv/bin/python3"
fi
if ! "${PYTHON}" -c 'import yaml' 2>/dev/null; then
    echo "error: Python 3 with PyYAML is required (Ubuntu: sudo apt install python3-yaml;" \
        "macOS: bash scripts/setup_macos.sh)" >&2
    exit 1
fi
export PYTHONPATH="${REPO}${PYTHONPATH:+:${PYTHONPATH}}"
exec "${PYTHON}" -m arc_sim.cli "$@"
