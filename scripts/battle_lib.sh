# Shared by scripts/profile_battle.sh and scripts/check_battle.sh: run Battle Practice
# in Match Autonomy the way an operator does (ArcSim's launcher and its API), and stop
# it again leaving nothing behind. Source it after setting OUT; it is not a program.
#
#   battle_start [VIEW]      launcher (own session, no browser), then the battle; sets
#                            BASE, TOKEN, RUN_ID, READY (epoch) and LAUNCHER_PID
#   api GET|POST PATH [JSON] the launcher API, as the dashboard page calls it
#   in_container ARGS...     a command in the sim container, in its ROS environment
#   battle_stop              Stop Simulation, then end the launcher's session
#   battle_leftovers         what is still running from this run (empty: nothing)

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TOOLS="$REPO/scripts/battle_tools.py"
SCENARIO=sentry_vs_opponent.yaml
LAUNCHER_PID="" LAUNCHER_SID="" TOKEN="" BASE="" RUN_ID="" READY=""

log() { printf '%s %s\n' "$(date +%T)" "$*" | tee -a "$OUT/battle.log" >&2; }
event() { printf '%s %s\n' "$(date +%s.%N)" "$*" >> "$OUT/events.log"; log "event: $*"; }
fail() { log "FAILED: $*"; exit 1; }
json() { python3 -c "import json,sys; d=json.load(sys.stdin); $1"; }
sleep_until() { python3 -c "import time,sys; time.sleep(max(0.0, float(sys.argv[1]) - time.time()))" "$1"; }
running_sim() { docker ps --filter 'name=^arc-sim$' --format '{{.Names}}' 2>/dev/null | grep -q .; }
in_container() { docker exec arc-sim /arc/docker/entry.sh "$@"; }

api() {
    if [[ $1 == GET ]]; then curl -sS -m 30 -H "X-Arc-Token: $TOKEN" "$BASE$2"
    else curl -sS -m 30 -X POST -H "X-Arc-Token: $TOKEN" -H 'Content-Type: application/json' \
        -d "${3:-{\}}" "$BASE$2"; fi
}

battle_start() {
    local view=${1:-visual} url="" previous state="-" _
    docker info >/dev/null 2>&1 || fail "Docker is not reachable (start Docker Desktop)"
    running_sim && fail "an arc-sim container is already running; stop it first (./arc down)"
    # Its own session (a non-interactive shell's background job is not a group leader, so
    # setsid runs the launcher in this PID): stopping the session reaches all it started.
    setsid "$REPO/arc" launcher --no-browser --port 0 </dev/null >"$OUT/launcher.log" 2>&1 &
    LAUNCHER_PID=$!
    for _ in $(seq 120); do
        url=$(grep -oE 'http://127\.0\.0\.1:[0-9]+/#t=[A-Za-z0-9_-]+' "$OUT/launcher.log" | head -1 || true)
        [[ -n $url ]] && break
        kill -0 "$LAUNCHER_PID" 2>/dev/null || fail "the launcher exited: $(tail -3 "$OUT/launcher.log")"
        sleep 0.5
    done
    [[ -n $url ]] || fail "the launcher printed no address"
    BASE=${url%%/#t=*} TOKEN=${url##*#t=}
    LAUNCHER_SID=$(ps -o sid= -p "$LAUNCHER_PID" | tr -d ' ')
    previous=$(basename "$(readlink "$REPO/runs/current" 2>/dev/null || echo none)")
    log "start: $(api POST /api/start "{\"scenario\": \"$SCENARIO\", \"view\": \"$view\", \"control_mode\": \"full\", \"autonomy_profile\": \"practice\"}")"
    for _ in $(seq 210); do
        read -r RUN_ID state < <(api GET /api/status | json 'r = d.get("run") or {}; print(r.get("id") or "-", r.get("state") or "-")')
        if [[ $RUN_ID != "$previous" && $RUN_ID != - ]]; then
            [[ $state == ready ]] && break
            [[ $state == stopped || $state == failed ]] && fail "run $RUN_ID ended while starting; see runs/$RUN_ID/backend.log"
        fi
        sleep 2
    done
    [[ $state == ready ]] || fail "the battle did not become ready (last: $RUN_ID $state)"
    # ./arc up marks the run ready, then starts the dashboard bridge; /api/match needs it.
    local bridge=""
    for _ in $(seq 60); do
        bridge=$(api GET /api/status | json 'print((d.get("bridge") or {}).get("ok"))')
        [[ $bridge == True ]] && break
        sleep 1
    done
    [[ $bridge == True ]] || fail "the dashboard bridge did not start in run $RUN_ID"
    # The new bridge needs a few seconds (DDS discovery) to receive the referee's state.
    local referee=""
    for _ in $(seq 60); do
        referee=$(api GET /api/match | json 'print(bool(d.get("referee_ros") and d.get("active")))')
        [[ $referee == True ]] && break
        sleep 1
    done
    [[ $referee == True ]] || fail "the referee state did not reach the dashboard in run $RUN_ID"
    READY=$(date +%s.%N)
    event "ready $RUN_ID"
}

battle_stop() {
    local errexit=0
    [[ $- == *e* ]] && errexit=1
    set +e
    if [[ -n $TOKEN ]] && kill -0 "$LAUNCHER_PID" 2>/dev/null; then
        api POST /api/stop '{}' >/dev/null
        for _ in $(seq 60); do
            [[ $(api GET /api/status | json 'print(d.get("active"))' 2>/dev/null) == False ]] && break
            sleep 2
        done
    fi
    if [[ -n $LAUNCHER_SID ]]; then
        # The launcher's own shutdown runs on SIGTERM; then whatever is left of its session.
        kill -TERM -- "-$LAUNCHER_SID" 2>/dev/null
        for _ in $(seq 40); do pgrep -s "$LAUNCHER_SID" >/dev/null || break; sleep 0.5; done
        pkill -KILL -s "$LAUNCHER_SID" 2>/dev/null
    fi
    TOKEN=""
    if (( errexit )); then set -e; fi
}

battle_leftovers() {
    # The sim container, anything left in the launcher's session, any bridge relay.
    running_sim && echo "container arc-sim is still running"
    [[ -n $LAUNCHER_SID ]] && ps -o pid=,args= -s "$LAUNCHER_SID" 2>/dev/null | sed 's/^/session: /'
    pgrep -af '[b]ridge_relay[.]py|docker exec -i arc-sim' | sed 's/^/relay: /'
    [[ -n $RUN_ID ]] && [[ $(json 'print(d.get("state"))' < "$REPO/runs/$RUN_ID/run.json" 2>/dev/null) != stopped ]] \
        && echo "runs/$RUN_ID is not marked stopped"
    return 0
}
