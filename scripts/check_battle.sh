#!/usr/bin/env bash
# Quick check that Battle Practice in Match Autonomy still works on this machine.
#
#   scripts/check_battle.sh [--view visual|headless] [--out DIR] [--ros-clock-hz N]
#
# Starts it the way an operator does (launcher API), then checks, printing PASS/FAIL:
#   start      the battle reaches ready
#   match      the match starts (/api/match) and the mission manager says APPROACH_OBJECTIVE
#   nav2       controller, planner, behavior server and bt_navigator are active; a goal runs
#   mcu        the virtual MCU and the production chassis adapter run, /mcu/bridge_healthy true
#   moving     the patrolling Sentry moves (the whole Nav2 -> MCU -> Gazebo chain)
#   auto-aim   aim_solution at >= 10 Hz, >= 50 % with a solution, gimbal within 10 deg median
#   health     HP below the default rules' HP threshold (through /api/match): RECOVER_HOME and a new goal home that
#              Nav2 runs; HP restored: APPROACH_OBJECTIVE and a patrol goal again. Whether
#              it reaches home depends on what live mapping has seen, so that is INFO only.
#   stop       Stop Simulation, then the launcher's session ends: no container, no process
#              of that session, no bridge relay, and the run marked stopped. Nothing is
#              found by name; only what this run started is looked at.
# Exit status 0 when everything passed. Logs in ~/sentry_battle_runs/check-<timestamp>/.
set -uo pipefail

VIEW=headless OUT=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --view) VIEW=$2; shift 2 ;;
        --out) OUT=$2; shift 2 ;;
        --ros-clock-hz) export ARC_ROS_CLOCK_HZ=$2; shift 2 ;;   # sim.launch.py ros_clock_hz
        -h|--help) sed -n '2,21p' "$0"; exit 0 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done
OUT=${OUT:-$HOME/sentry_battle_runs/check-$(date +%Y%m%d-%H%M%S)}
mkdir -p "$OUT"
source "$(dirname "${BASH_SOURCE[0]}")/battle_lib.sh"
LOW_HP=100  # real HP (0-400): a quarter of full health, below the default sentry_rules.xml threshold 252
FAILED=()
result() {  # result NAME PASS|FAIL DETAIL
    printf '%-4s  %-16s %s\n' "$2" "$1" "$3" | tee -a "$OUT/check.txt"
    [[ $2 == PASS ]] || FAILED+=("$1")
}
phase() {  # phase NAME [ARGS...]: battle_tools.py check in the container; its lines join ours
    local output status
    output=$(in_container python3 /arc/scripts/battle_tools.py check --phase "$@" 2>>"$OUT/check.err")
    status=$?
    printf '%s\n' "$output" | tee -a "$OUT/check.txt"
    [[ $status == 0 && -n $output ]] || FAILED+=("$1")
}
STAGE=start
finish() {
    trap - EXIT INT TERM
    # A start that failed, or a check cut short, exits through here: never ALL PASS.
    [[ $STAGE == done ]] || result "$STAGE" FAIL "did not finish; see $OUT/battle.log"
    battle_stop
    local leftovers
    leftovers=$(battle_leftovers)
    if [[ -n $leftovers ]]; then
        result stop FAIL "left running: $(echo "$leftovers" | tr '\n' ';')"
        running_sim && "$REPO/arc" down >>"$OUT/battle.log" 2>&1   # ArcSim's own container only
    else
        result stop PASS "no container, no process of the launcher's session, no relay; run marked stopped"
    fi
    if [[ ${#FAILED[@]} -eq 0 ]]; then echo "ALL PASS ($OUT)"; exit 0; fi
    echo "FAIL: ${FAILED[*]} ($OUT)"; exit 1
}
trap finish EXIT INT TERM

battle_start "$VIEW"   # on failure it exits, and finish reports and cleans up
result start PASS "run $RUN_ID ready"
STAGE=checks

event "match start: $(api POST /api/match '{"action": "start"}' | json 'print(d.get("error") or "submitted")' 2>&1)"
state=""
for _ in $(seq 20); do   # the reply shows the referee's state before it has published the change
    state=$(api GET /api/match | json 'print(d.get("state"))' 2>&1)
    [[ $state == running ]] && break
    sleep 0.5
done
[[ $state == running ]] || result match FAIL "/api/match state $state after start (want running)"
phase running --timeout 60 --window 5

read -r robot hp < <(api GET /api/match | json 'r = (d.get("robots") or [{}])[0]; print(r.get("id", "-"), (r.get("hp") or {}).get("value", "-"))')
if [[ $hp =~ ^[0-9]+$ ]]; then
    event "hp $LOW_HP: $(api POST /api/match "{\"action\": \"set\", \"robot\": \"$robot\", \"field\": \"hp\", \"value\": $LOW_HP}" | json 'print(d.get("error") or "ok")' 2>&1)"
    phase recover --timeout 20 --window 8
    sleep 2   # the bridge accepts one referee change every 1.5 s
    event "hp $hp: $(api POST /api/match "{\"action\": \"set\", \"robot\": \"$robot\", \"field\": \"hp\", \"value\": $hp}" | json 'print(d.get("error") or "ok")' 2>&1)"
    phase resume --timeout 20 --window 8
else
    result health FAIL "no Sentry HP from /api/match ($robot $hp)"
fi
STAGE=done
