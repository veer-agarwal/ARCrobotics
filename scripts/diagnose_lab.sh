#!/usr/bin/env bash
# Read-only host/container evidence. Run from the operator's terminal:
# sudo -v
# bash scripts/diagnose_lab.sh
set -euo pipefail
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
out=$(mktemp -d "$repo/runs/lab-diagnostic-XXXXXXXX")
dock=(docker)
if ! docker info >/dev/null 2>&1; then dock=(sudo -n docker); fi
if ! "${dock[@]}" info >/dev/null 2>&1; then
    echo 'Docker unavailable. Run sudo -v in this terminal, then retry.' >&2
    exit 1
fi
echo "Saving read-only evidence to $out (about 20 seconds for an active sim)."
{
    date -Is
    lscpu
    free -h
    nvidia-smi || true
    dpkg-query -W nvidia-container-toolkit libnvidia-container1 2>&1 || true
    "${dock[@]}" info --format '{{json .Runtimes}}'
    "${dock[@]}" ps --format '{{.Names}} {{.Status}}'
} > "$out/host.txt" 2>&1
if [[ -f $repo/runs/current/run.json ]]; then
    cp "$repo/runs/current/run.json" "$out/run.json"
fi
if [[ -z $("${dock[@]}" ps --quiet --filter 'name=^arc-sim$') ]]; then
    echo "No active simulator; host evidence saved to $out"
    exit 0
fi
"${dock[@]}" inspect --format '{{json .HostConfig}}' arc-sim > "$out/container-config.json"
"${dock[@]}" exec arc-sim bash -c '
    printenv | sort | sed -n "/^NVIDIA/p; /^GZ_/p; /^ROS_/p; /^RMW_/p; /^LIBGL/p; /^MESA/p"
    ls -l /dev/nvidia* /dev/dri 2>&1 || true
    grep -hE "GL_RENDERER|GL_VENDOR|GL_VERSION|EGL Device" "$HOME/.gz/rendering/ogre2.log" || true
' > "$out/renderer.txt" 2>&1
started=$(date +%s)
"${dock[@]}" exec arc-sim /arc/docker/entry.sh python3 /arc/scripts/battle_tools.py sample \
    --start-at "$started" --duration 20 --interval 2 > "$out/processes.jsonl" 2> "$out/processes.err" &
sample_pid=$!
"${dock[@]}" exec arc-sim bash -c '
    world=$(gz topic -l | sed -n "\\|^/world/[^/]*/stats$|{p;q;}")
    test -n "$world" || exit 1
    timeout 20 gz topic -e -t "$world"
' > "$out/gz-stats.txt" 2> "$out/gz-stats.err" &
stats_pid=$!
wait "$sample_pid" || echo 'Process sampler failed; inspect processes.err.'
wait "$stats_pid" || true # timeout normally exits 124
"${dock[@]}" logs --tail 300 arc-sim > "$out/container.log" 2>&1 || true
echo "Evidence saved to $out"
