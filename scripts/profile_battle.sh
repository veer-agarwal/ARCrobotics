#!/usr/bin/env bash
# Profile one fixed-length Battle Practice match in Match Autonomy on this machine.
#
#   scripts/profile_battle.sh [--duration 180] [--warmup 30] [--interval 2]
#                             [--view visual|headless] [--out DIR] [--no-hp-change]
#
# The run goes the way an operator's does: ArcSim's launcher (no browser) starts
# Battle Practice in Match Autonomy through its API, the match is started, and a
# poller requests what an open dashboard page requests. After --warmup seconds a
# --duration window is measured. At 40 % of it the Sentry's HP drops below the
# production mission manager's minimum_hp (250) and at 70 % it is restored, so the
# behavior node sends the same Nav2 goals in every run. Then everything is stopped.
#
# Saved in ~/sentry_battle_runs/<timestamp>/ (or --out):
#   environment.txt   WSL cores/RAM, .wslconfig, Windows host, GPU, Docker, git
#   container_env.txt DDS/RMW and GPU environment and the renderer Gazebo uses
#   processes.jsonl   per-process CPU and RSS, Gazebo server threads, Nav2 goal
#                     results, behavior/mission state (scripts/profile_battle.py sample)
#   gz_stats.txt      Gazebo world statistics; rtf.csv: real-time factor over time
#   host.csv          whole WSL VM CPU, memory, GPU utilization
#   dashboard.csv     latency of every dashboard request
#   events.log        match start and HP changes (epoch seconds)
#   summary.md/json   the numbers above, reduced
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROFILER="$REPO/scripts/profile_battle.py"
DURATION=180 WARMUP=30 INTERVAL=2 VIEW=visual OUT="" HP_CHANGE=1
SCENARIO=sentry_vs_opponent.yaml LOW_HP=100   # below minimum_hp 250 (mission_manager.yaml)

while [[ $# -gt 0 ]]; do
    case "$1" in
        --duration) DURATION=$2; shift 2 ;;
        --warmup) WARMUP=$2; shift 2 ;;
        --interval) INTERVAL=$2; shift 2 ;;
        --view) VIEW=$2; shift 2 ;;
        --out) OUT=$2; shift 2 ;;
        --no-hp-change) HP_CHANGE=0; shift ;;
        -h|--help) sed -n '2,25p' "$0"; exit 0 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done
[[ $VIEW == visual || $VIEW == headless ]] || { echo "--view must be visual or headless" >&2; exit 2; }
OUT=${OUT:-$HOME/sentry_battle_runs/$(date +%Y%m%d-%H%M%S)}
mkdir -p "$OUT"

log() { printf '%s %s\n' "$(date +%T)" "$*" | tee -a "$OUT/profile.log" >&2; }
event() { printf '%s %s\n' "$(date +%s.%N)" "$*" >> "$OUT/events.log"; log "event: $*"; }
fail() { log "FAILED: $*"; exit 1; }
json() { python3 -c "import json,sys; d=json.load(sys.stdin); $1"; }
sleep_until() { python3 -c "import time,sys; time.sleep(max(0.0, float(sys.argv[1]) - time.time()))" "$1"; }
running_sim() { docker ps --filter 'name=^arc-sim$' --format '{{.Names}}' 2>/dev/null | grep -q .; }

docker info >/dev/null 2>&1 || fail "Docker is not reachable (start Docker Desktop)"
running_sim && fail "an arc-sim container is already running; stop it first (./arc down)"

# ---------------------------------------------------------------- environment
{
    echo "## date"; date -Is
    echo "## git"; git -C "$REPO" log -1 --format='%h %D %s'; git -C "$REPO" status --short | head -20
    echo "## profile"; echo "scenario $SCENARIO, control_mode full, view $VIEW, warmup ${WARMUP}s, window ${DURATION}s, hp change $HP_CHANGE"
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

# ---------------------------------------------------------------- launcher and start
LAUNCHER_PID="" TOKEN="" BASE="" COLLECTORS=()
stop_all() {
    set +e
    if [[ -n $TOKEN ]] && kill -0 "$LAUNCHER_PID" 2>/dev/null; then
        curl -sS -m 30 -X POST -H "X-Arc-Token: $TOKEN" -H 'Content-Type: application/json' -d '{}' \
            "$BASE/api/stop" >/dev/null
        for _ in $(seq 60); do
            active=$(curl -sS -m 10 -H "X-Arc-Token: $TOKEN" "$BASE/api/status" | json 'print(d.get("active"))' 2>/dev/null)
            [[ $active == False ]] && break
            sleep 2
        done
    fi
    for pid in "${COLLECTORS[@]}"; do kill "$pid" 2>/dev/null; done
    if [[ -n $LAUNCHER_PID ]] && kill -0 "$LAUNCHER_PID" 2>/dev/null; then
        kill -TERM -- "-$LAUNCHER_PID" 2>/dev/null
        for _ in $(seq 40); do kill -0 "$LAUNCHER_PID" 2>/dev/null || break; sleep 0.5; done
        kill -KILL -- "-$LAUNCHER_PID" 2>/dev/null
    fi
    running_sim && { log "arc-sim still running after stop; ./arc down"; "$REPO/arc" down >>"$OUT/profile.log" 2>&1; }
    LAUNCHER_PID="" TOKEN=""
    set -e
}
trap stop_all EXIT INT TERM

log "output: $OUT"
# Its own session, so stopping it reaches every process it started.
setsid "$REPO/arc" launcher --no-browser --port 0 </dev/null >"$OUT/launcher.log" 2>&1 &
LAUNCHER_PID=$!
url=""
for _ in $(seq 120); do
    url=$(grep -oE 'http://127\.0\.0\.1:[0-9]+/#t=[A-Za-z0-9_-]+' "$OUT/launcher.log" | head -1 || true)
    [[ -n $url ]] && break
    kill -0 "$LAUNCHER_PID" 2>/dev/null || fail "the launcher exited: $(tail -3 "$OUT/launcher.log")"
    sleep 0.5
done
[[ -n $url ]] || fail "the launcher printed no address"
BASE=${url%%/#t=*} TOKEN=${url##*#t=}
api() {  # api GET|POST PATH [BODY]: the launcher, as the dashboard page calls it
    if [[ $1 == GET ]]; then curl -sS -m 30 -H "X-Arc-Token: $TOKEN" "$BASE$2"
    else curl -sS -m 30 -X POST -H "X-Arc-Token: $TOKEN" -H 'Content-Type: application/json' -d "${3:-{\}}" "$BASE$2"; fi
}
BRIDGE=http://127.0.0.1:8767
bridge() {  # bridge GET|POST PATH [BODY]: the dashboard bridge, from inside the container
    # The launcher forwards the dashboard's referee inputs to this same endpoint. It is
    # called from inside the container because WSL cannot always reach the container's
    # 127.0.0.1 (Docker Desktop without host networking); environment.txt records which.
    docker exec arc-sim python3 -c '
import sys, urllib.error, urllib.request
method, url, body = sys.argv[1:4]
request = urllib.request.Request(url, data=body.encode() if method == "POST" else None, method=method,
                                 headers={"Content-Type": "application/json"})
try:
    with urllib.request.urlopen(request, timeout=10) as reply:
        print(reply.read().decode())
except urllib.error.HTTPError as error:
    print(error.read().decode())
' "$1" "$BRIDGE$2" "${3:-{\}}"
}

previous=$(basename "$(readlink "$REPO/runs/current" 2>/dev/null || echo none)")
reply=$(api POST /api/start "{\"scenario\": \"$SCENARIO\", \"view\": \"$VIEW\", \"control_mode\": \"full\", \"autonomy_profile\": \"practice\"}")
log "start: $reply"
run_id="" state=""
for _ in $(seq 210); do
    read -r run_id state < <(api GET /api/status | json 'r = d.get("run") or {}; print(r.get("id") or "-", r.get("state") or "-")')
    if [[ $run_id != "$previous" && $run_id != - ]]; then
        [[ $state == ready ]] && break
        [[ $state == stopped || $state == failed ]] && fail "run $run_id ended while starting; see runs/$run_id/backend.log"
    fi
    sleep 2
done
[[ $state == ready ]] || fail "the match did not become ready (last: $run_id $state)"
READY=$(date +%s.%N)
event "ready $run_id"
START_AT=$(python3 -c "print(f'{$READY + $WARMUP:.3f}')")
echo "$run_id" > "$OUT/arc_run_id"

# What the container uses: DDS/RMW settings, GPU devices and Gazebo's renderer.
docker exec arc-sim /arc/docker/entry.sh bash -c '
    printenv | grep -E "^(RMW_|ROS_|FASTRTPS|FASTDDS|CYCLONE|GZ_|GALLIUM|MESA|LIBGL|__GLX|NVIDIA|QT_)" | sort
    echo "-- ros2 doctor (middleware)"; timeout 30 ros2 doctor --report 2>/dev/null | sed -n "/RMW MIDDLEWARE/,/^ *$/p"
    echo "-- GPU devices"; ls -l /dev/dxg /dev/dri 2>&1 | head -5
    echo "-- Gazebo renderer (ogre2.log)"; grep -hE "GL_RENDERER|GL_VENDOR|GL_VERSION|EGL Device" "$HOME/.gz/rendering/ogre2.log" 2>/dev/null | sort -u -k2 | head -8
' > "$OUT/container_env.txt" 2>&1 || true
WORLD=$(docker exec arc-sim /arc/docker/entry.sh bash -c 'gz topic -l' 2>/dev/null | grep -oE '^/world/[^/]+/stats$' | head -1 || true)
[[ -n $WORLD ]] || fail "no Gazebo world statistics topic"
{
    echo "## dashboard bridge reachable from WSL (the launcher's path to the live map, referee and HP)"
    curl -sS -m 3 -o /dev/null -w '%{http_code}\n' "$BRIDGE/health" 2>&1 || true
    echo "## dashboard bridge from inside the container"
    bridge GET /health | head -c 300; echo
} >> "$OUT/environment.txt" 2>&1

# ---------------------------------------------------------------- collectors
docker exec arc-sim /arc/docker/entry.sh python3 /arc/scripts/profile_battle.py sample \
    --start-at "$START_AT" --duration "$DURATION" --interval "$INTERVAL" \
    >"$OUT/processes.jsonl" 2>"$OUT/sample.err" &
COLLECTORS+=($!)
python3 "$PROFILER" host --start-at "$START_AT" --duration "$DURATION" --interval "$INTERVAL" \
    >"$OUT/host.csv" 2>>"$OUT/collectors.err" &
COLLECTORS+=($!)
python3 "$PROFILER" dashboard --base "$BASE" --token "$TOKEN" --start-at "$START_AT" --duration "$DURATION" \
    >"$OUT/dashboard.csv" 2>>"$OUT/collectors.err" &
COLLECTORS+=($!)
docker exec arc-sim python3 /arc/scripts/profile_battle.py dashboard --bridge --base "$BRIDGE" \
    --start-at "$START_AT" --duration "$DURATION" >"$OUT/bridge.csv" 2>>"$OUT/collectors.err" &
COLLECTORS+=($!)
( sleep_until "$START_AT"
  docker exec arc-sim /arc/docker/entry.sh bash -c "timeout $DURATION gz topic -e -t $WORLD" \
      >"$OUT/gz_stats.txt" 2>>"$OUT/collectors.err" || true ) &
COLLECTORS+=($!)

# ---------------------------------------------------------------- the match
referee() {  # the referee state the bridge reports: game progress, HP, behavior
    bridge GET /referee | json 'g = d.get("game") or {}; r = d.get("robot") or {}
print(g.get("game_progress", "-"), r.get("current_hp", "-"), (d.get("behavior") or {}).get("mission", "-"))'
}
event "match start: $(bridge POST /referee '{"action": "start"}' | head -c 200)"
sleep 3
read -r progress initial_hp mission < <(referee)
log "game_progress $progress, HP $initial_hp, mission $mission; window starts in ${WARMUP}s, lasts ${DURATION}s"
if [[ $HP_CHANGE == 1 && $initial_hp =~ ^[0-9]+$ ]]; then
    sleep_until "$(python3 -c "print($START_AT + 0.4 * $DURATION)")"
    event "hp $LOW_HP: $(bridge POST /referee "{\"action\": \"set\", \"field\": \"hp\", \"value\": $LOW_HP}" | head -c 200)"
    sleep 5; event "after hp $LOW_HP: progress/HP/mission $(referee)"
    sleep_until "$(python3 -c "print($START_AT + 0.7 * $DURATION)")"
    event "hp $initial_hp: $(bridge POST /referee "{\"action\": \"set\", \"field\": \"hp\", \"value\": $initial_hp}" | head -c 200)"
    sleep 5; event "after hp $initial_hp: progress/HP/mission $(referee)"
else
    log "no HP change (HP unknown, or --no-hp-change)"
fi
wait "${COLLECTORS[@]}" || true
COLLECTORS=()
event "window end"

# ---------------------------------------------------------------- stop, verify, summarize
stop_all
if running_sim; then log "WARNING: arc-sim is still running"; else log "stopped: no arc-sim container left"; fi
mkdir -p "$OUT/arc_run"
cp "$REPO/runs/$run_id/run.json" "$REPO/runs/$run_id/summary.json" "$OUT/arc_run/" 2>/dev/null || true
echo "$REPO/runs/$run_id" > "$OUT/arc_run/path"
python3 "$PROFILER" summarize "$OUT"
