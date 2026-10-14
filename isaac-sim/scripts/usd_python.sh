#!/usr/bin/env bash
# Run a USD-authoring script with Isaac Sim's bundled Python.
#
#   scripts/usd_python.sh -m arc_isaac.assets.build_arena
#
# Run this on the workstation, from any directory.
#
# The asset builders only author USD. They do not need a renderer or a physics
# scene, so they do not start SimulationApp, which saves about 30 s per run.
# Isaac's `python.sh` alone cannot import `pxr`: the bindings live in the
# `omni.usd.libs` extension and their shared objects are not on the loader
# path until an extension host sets it up. This script sets both paths.
#
# The extension directory name carries a version and a build hash, so it is
# globbed rather than written out. If Isaac Sim is upgraded and the glob stops
# matching, this script fails with a clear message instead of a confusing
# ImportError deep inside pxr.
set -euo pipefail

ISAACSIM_ROOT="${ISAACSIM_ROOT:-$HOME/isaacsim}"

if [ ! -x "${ISAACSIM_ROOT}/python.sh" ]; then
    echo "error: no Isaac Sim at ${ISAACSIM_ROOT}" >&2
    echo "set ISAACSIM_ROOT, or install per README.md" >&2
    exit 1
fi

shopt -s nullglob
USD_LIBS=("${ISAACSIM_ROOT}"/extscache/omni.usd.libs-*/)
shopt -u nullglob

if [ ${#USD_LIBS[@]} -eq 0 ]; then
    echo "error: no omni.usd.libs-* in ${ISAACSIM_ROOT}/extscache" >&2
    echo "the USD bindings moved; update this script" >&2
    exit 1
fi

USD_DIR="${USD_LIBS[0]%/}"

# omni.usd.libs carries core USD (Usd, UsdGeom, UsdPhysics, UsdShade).
# PhysxSchema, which holds the PhysX-specific attributes such as solver
# iteration counts, ships separately in omni.usd.schema.physx. Add every
# omni.usd.schema.* extension so any schema module imports the same way.
PY_PATHS="${USD_DIR}"
LIB_PATHS="${USD_DIR}/bin"

shopt -s nullglob
for schema in "${ISAACSIM_ROOT}"/extscache/omni.usd.schema.*/; do
    schema="${schema%/}"
    [ -d "${schema}/pxr" ] || continue
    PY_PATHS="${PY_PATHS}:${schema}"
    [ -d "${schema}/bin" ] && LIB_PATHS="${LIB_PATHS}:${schema}/bin"
done
shopt -u nullglob

export PYTHONPATH="${PY_PATHS}${PYTHONPATH:+:${PYTHONPATH}}"
export LD_LIBRARY_PATH="${LIB_PATHS}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"

exec "${ISAACSIM_ROOT}/python.sh" "$@"
