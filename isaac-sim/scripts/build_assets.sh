#!/usr/bin/env bash
# Rebuild every generated USD asset from the Gazebo-side sources.
#
#   scripts/build_assets.sh
#
# Run on the workstation. Needs Isaac Sim (ISAACSIM_ROOT, default ~/isaacsim)
# and the controls_odin1_nav checkout (ARC_CONTROLS_ROOT, default
# ../controls_odin1_nav). Afterwards it refreshes sources.lock, so the lock
# always names the sources the committed assets were built from.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

scripts/usd_python.sh -m arc_isaac.assets.build_arena
scripts/usd_python.sh -m arc_isaac.assets.build_arena --subset red_half
scripts/usd_python.sh -m arc_isaac.assets.build_sentry
python3 -m arc_isaac.assets.build_params
python3 scripts/check_sources.py --update
