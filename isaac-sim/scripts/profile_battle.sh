#!/usr/bin/env bash
# Profile one fixed-length Battle Practice match in Match Autonomy on this machine.
#
#   scripts/profile_battle.sh [--duration 180] [--warmup 30] [--interval 2]
#                             [--view visual|headless] [--out DIR] [--no-hp-change]
#                             [--ros-clock-hz N]
#
# The run goes the way an operator's does: ArcSim's launcher (no browser) starts
# Battle Practice in Match Autonomy through its API, the match is started and the HP
# changed through the same /api/match the dashboard uses, and a poller requests what
# an open dashboard page requests. After --warmup seconds a --duration window is
# measured. At 40 % of it the Sentry's HP drops below the default rules' HP
# threshold (63, sentry_rules.xml) and at 70 % it is restored, so the behavior node sends
# the same Nav2 goals in every run. Then everything is stopped (scripts/battle_lib.sh).
# --ros-clock-hz N limits the ROS /clock to N Hz (sim.launch.py ros_clock_hz, through
# ARC_ROS_CLOCK_HZ); without it the run uses the launch's default.
#
# Saved in ~/sentry_battle_runs/<timestamp>/ (or --out):
#   environment.txt   WSL cores/RAM, .wslconfig, Windows host, GPU, Docker, git
#   container_env.txt DDS/RMW and GPU environment and the renderer Gazebo uses
#   processes.jsonl   per-process CPU and RSS, Gazebo server threads, Nav2 goal
#                     results, behavior/mission state (scripts/battle_tools.py sample)
#   gz_stats.txt      Gazebo world statistics; rtf.csv: real-time factor over time
#   host.csv          whole WSL VM CPU, memory, GPU utilization
#   dashboard.csv     latency of the dashboard's requests to the launcher;
#   bridge.csv        and of the launcher's requests to the bridge, from inside
#   events.log        match start and HP changes (epoch seconds)
#   summary.md/json   the numbers above, reduced
set -euo pipefail

DURATION=180 WARMUP=30 INTERVAL=2 VIEW=visual OUT="" HP_CHANGE=1
LOW_HP=100  # real HP (0-400): a quarter of full health, below the default sentry_rules.xml threshold 252
while [[ $# -gt 0 ]]; do
    case "$1" in
        --duration) DURATION=$2; shift 2 ;;
        --warmup) WARMUP=$2; shift 2 ;;
        --interval) INTERVAL=$2; shift 2 ;;
        --view) VIEW=$2; shift 2 ;;
        --out) OUT=$2; shift 2 ;;
        --no-hp-change) HP_CHANGE=0; shift ;;
        --ros-clock-hz) export ARC_ROS_CLOCK_HZ=$2; shift 2 ;;
        -h|--help) sed -n '2,30p' "$0"; exit 0 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done
[[ $VIEW == visual || $VIEW == headless ]] || { echo "--view must be visual or headless" >&2; exit 2; }
OUT=${OUT:-$HOME/sentry_battle_runs/$(date +%Y%m%d-%H%M%S)}
mkdir -p "$OUT"
source "$(dirname "${BASH_SOURCE[0]}")/battle_lib.sh"

# ---------------------------------------------------------------- environment
{
    echo "## date"; date -Is
    echo "## git"; git -C "$REPO" log -1 --format='%h %D %s'; git -C "$REPO" status --short | head -20
    echo "## profile"; echo "scenario $SCENARIO, control_mode full, view $VIEW, warmup ${WARMUP}s, window ${DURATION}s, hp change $HP_CHANGE, ros_clock_hz ${ARC_ROS_CLOCK_HZ:-default}"
    echo "## WSL"; uname -r; echo "nproc $(nproc)"; free -m
    echo "## .wslconfig"
    if command -v cmd.exe >/dev/null && command -v wslpath >/dev/null; then
        profile="$(cd /mnt/c 2>/dev/null && cmd.exe /c 'echo %USERPROFILE%' 2>/dev/null | tr -d '\r')"
        cat "$(wslpath "$profile")/.wslconfig" 2>/dev/null || echo "(none: WSL defaults, all logical processors, 50% of host memory)"
        echo "## Windows host"
        (cd /mnt/c && timeout 30 powershell.exe -NoProfile -Command \
            "\$p = Get-CimInstance Win32_Processor | Select-Object -First 1; \$p.Name + ', ' + \$p.NumberOfCores + ' cores / ' + \$p.NumberOfLogicalProcessors + ' threads, RAM ' + [math]::Round((Get-CimInstance Win32_ComputerSystem).TotalPhysicalMemory/1GB,1) + ' GB'" \
            2>/dev/null | tr -d '\r') || true
    else
        echo "(not WSL)"
    fi
    echo "## GPU (host)"; nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader 2>/dev/null || echo "(no nvidia-smi)"
    echo "## Docker"; docker info --format 'server {{.ServerVersion}}, {{.NCPU}} CPUs, {{.MemTotal}} bytes, kernel {{.KernelVersion}}, {{.OperatingSystem}}'
    echo "## image"; docker image inspect arc-sim:humble --format '{{.Id}} {{.Created}}' 2>/dev/null || true
} > "$OUT/environment.txt" 2>&1

# ---------------------------------------------------------------- start
COLLECTORS=()
cleanup() {
    set +e
    for pid in "${COLLECTORS[@]}"; do kill "$pid" 2>/dev/null; done
    battle_stop
    running_sim && { log "arc-sim still running after stop; ./arc down"; "$REPO/arc" down >>"$OUT/battle.log" 2>&1; }
}
trap cleanup EXIT INT TERM
log "output: $OUT"
battle_start "$VIEW"
START_AT=$(python3 -c "print(f'{$READY + $WARMUP:.3f}')")
echo "$RUN_ID" > "$OUT/arc_run_id"

# What the container uses: DDS/RMW settings, GPU devices and Gazebo's renderer.
in_container bash -c '
    printenv | grep -E "^(RMW_|ROS_|FASTRTPS|FASTDDS|CYCLONE|GZ_|GALLIUM|MESA|LIBGL|__GLX|NVIDIA|QT_)" | sort
    echo "-- ros2 doctor (middleware)"; timeout 30 ros2 doctor --report 2>/dev/null | sed -n "/RMW MIDDLEWARE/,/^ *$/p"
    echo "-- GPU devices"; ls -l /dev/dxg /dev/dri 2>&1 | head -5
    echo "-- Gazebo renderer (ogre2.log)"; grep -hE "GL_RENDERER|GL_VENDOR|GL_VERSION|EGL Device" "$HOME/.gz/rendering/ogre2.log" 2>/dev/null | sort -u -k2 | head -8
' > "$OUT/container_env.txt" 2>&1 || true
WORLD=$(in_container bash -c 'gz topic -l' 2>/dev/null | grep -oE '^/world/[^/]+/stats$' | head -1 || true)
[[ -n $WORLD ]] || fail "no Gazebo world statistics topic"
{
    echo "## dashboard bridge directly from WSL (refused with Docker Desktop: the launcher then relays)"
    curl -sS -m 3 -o /dev/null -w '%{http_code}\n' "http://127.0.0.1:8767/health" 2>&1 || true
} >> "$OUT/environment.txt" 2>&1

# ---------------------------------------------------------------- collectors
in_container python3 /arc/scripts/battle_tools.py sample \
    --start-at "$START_AT" --duration "$DURATION" --interval "$INTERVAL" \
    >"$OUT/processes.jsonl" 2>"$OUT/sample.err" &
COLLECTORS+=($!)
python3 "$TOOLS" host --start-at "$START_AT" --duration "$DURATION" --interval "$INTERVAL" \
    >"$OUT/host.csv" 2>>"$OUT/collectors.err" &
COLLECTORS+=($!)
python3 "$TOOLS" dashboard --base "$BASE" --token "$TOKEN" --start-at "$START_AT" --duration "$DURATION" \
    >"$OUT/dashboard.csv" 2>>"$OUT/collectors.err" &
COLLECTORS+=($!)
docker exec arc-sim python3 /arc/scripts/battle_tools.py dashboard --bridge --base http://127.0.0.1:8767 \
    --start-at "$START_AT" --duration "$DURATION" >"$OUT/bridge.csv" 2>>"$OUT/collectors.err" &
COLLECTORS+=($!)
( sleep_until "$START_AT"
  in_container bash -c "timeout $DURATION gz topic -e -t $WORLD" >"$OUT/gz_stats.txt" 2>>"$OUT/collectors.err" || true ) &
COLLECTORS+=($!)

# ---------------------------------------------------------------- the match (the dashboard's /api/match)
match() {  # match state, HP and behavior mission
    api GET /api/match | json 'r = (d.get("robots") or [{}])[0]
print(d.get("state", "-"), r.get("id", "-"), (r.get("hp") or {}).get("value", "-"), (d.get("behavior") or {}).get("mission", "-"))'
}
event "match start: $(api POST /api/match '{"action": "start"}' | json 'print(d.get("error") or "submitted")' 2>&1)"
sleep 3
read -r state robot initial_hp mission < <(match)
log "match $state, $robot HP $initial_hp, mission $mission; window starts in ${WARMUP}s, lasts ${DURATION}s"
if [[ $HP_CHANGE == 1 && $initial_hp =~ ^[0-9]+$ ]]; then
    for step in "0.4 $LOW_HP" "0.7 $initial_hp"; do
        read -r at hp <<<"$step"
        sleep_until "$(python3 -c "print($START_AT + $at * $DURATION)")"
        event "hp $hp: $(api POST /api/match "{\"action\": \"set\", \"robot\": \"$robot\", \"field\": \"hp\", \"value\": $hp}" | json 'print(d.get("error") or "ok")' 2>&1)"
        sleep 5; event "after hp $hp: state/robot/HP/mission $(match)"
    done
else
    log "no HP change (HP unknown, or --no-hp-change)"
fi
wait "${COLLECTORS[@]}" || true
COLLECTORS=()
event "window end"

# ---------------------------------------------------------------- stop, verify, summarize
battle_stop
leftovers=$(battle_leftovers)
if [[ -n $leftovers ]]; then log "WARNING: left running: $leftovers"; else log "stopped: nothing left running"; fi
mkdir -p "$OUT/arc_run"
cp "$REPO/runs/$RUN_ID/run.json" "$REPO/runs/$RUN_ID/summary.json" "$OUT/arc_run/" 2>/dev/null || true
echo "$REPO/runs/$RUN_ID" > "$OUT/arc_run/path"
python3 "$TOOLS" summarize "$OUT"
