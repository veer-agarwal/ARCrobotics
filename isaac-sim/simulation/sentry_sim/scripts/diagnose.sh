#!/usr/bin/env bash
# sentry_sim diagnostics: versions, stale processes, env, model expansion, live gz + ROS checks.
#
#   source install/setup.bash
#   ros2 run sentry_sim diagnose.sh            # or: bash src/sentry_sim/scripts/diagnose.sh
#   ros2 run sentry_sim diagnose.sh --kill     # also pkill stale gz sim / bridge / rsp / swerve_controller
#
# Sections 5 and 6 only run when a Gazebo server is reachable (gz topic -l succeeds).
# Nothing here is fatal: every check records PASS / WARN and a summary is printed at the end.
set -u

KILL=0
for a in "$@"; do
  case "$a" in
    --kill) KILL=1 ;;
    -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
    *) echo "unknown option: $a (use --kill)"; exit 2 ;;
  esac
done

RESULTS=()
pass() { echo "  [PASS] $*"; RESULTS+=("PASS  $*"); }
warn() { echo "  [WARN] $*"; RESULTS+=("WARN  $*"); }
info() { echo "  $*"; }
hdr()  { echo; echo "=== $* ==="; }
have() { command -v "$1" >/dev/null 2>&1; }

# ---------------------------------------------------------------------------------------------
hdr "1. versions"
if have gz; then
  GZV=$(gz sim --version 2>/dev/null | head -1)
  if [ -n "$GZV" ]; then pass "gz sim: $GZV"; else warn "gz found but 'gz sim --version' failed (gz-sim not installed? gz-harmonic expected)"; fi
  case "$GZV" in *" 8."*) ;; *) [ -n "$GZV" ] && warn "expected gz-sim 8.x (Harmonic), got: $GZV" ;; esac
else
  warn "gz CLI not found in PATH (install ros-humble-ros-gz / gz-harmonic)"
fi

info "ROS_DISTRO=${ROS_DISTRO:-<unset>}"
if [ "${ROS_DISTRO:-}" = "humble" ]; then pass "ROS_DISTRO is humble"; else warn "ROS_DISTRO is '${ROS_DISTRO:-}' (expected humble; did you source install/setup.bash?)"; fi

SHARE=""
if have ros2; then
  PREFIX=$(ros2 pkg prefix sentry_sim 2>/dev/null)
  if [ -n "$PREFIX" ]; then
    SHARE="$PREFIX/share/sentry_sim"
    pass "sentry_sim prefix: $PREFIX"
    if [ -L "$SHARE/urdf" ] || [ -L "$SHARE/launch" ]; then
      pass "share/sentry_sim/urdf is a symlink (colcon --symlink-install: edits to urdf/worlds/launch are live)"
    else
      warn "share/sentry_sim/urdf is a copy, not a symlink: rebuild after edits, or use 'colcon build --symlink-install'"
    fi
  else
    warn "ros2 pkg prefix sentry_sim failed (workspace not built/sourced)"
  fi
else
  warn "ros2 CLI not found in PATH"
fi
if [ -z "$SHARE" ]; then
  # fall back to the source tree next to this script
  SHARE=$(cd "$(dirname "$0")/.." 2>/dev/null && pwd)
  info "using source tree as share dir: $SHARE"
fi
for tool in xacro ros2 gz pgrep timeout xmllint; do have "$tool" || warn "tool missing: $tool"; done

# ---------------------------------------------------------------------------------------------
hdr "2. stale processes"
PAT="gz sim|parameter_bridge|robot_state_publisher|swerve_controller"
STALE=$(pgrep -af "$PAT" 2>/dev/null | grep -v -E "diagnose\.sh|pgrep" || true)
if [ -n "$STALE" ]; then
  echo "$STALE" | sed 's/^/  /'
  if [ "$KILL" = 1 ]; then
    pkill -f "gz sim" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null
    pkill -f robot_state_publisher 2>/dev/null; pkill -f swerve_controller 2>/dev/null
    sleep 1
    LEFT=$(pgrep -af "$PAT" 2>/dev/null | grep -v -E "diagnose\.sh|pgrep" || true)
    if [ -n "$LEFT" ]; then pkill -9 -f "gz sim" 2>/dev/null; sleep 1; fi
    LEFT=$(pgrep -af "$PAT" 2>/dev/null | grep -v -E "diagnose\.sh|pgrep" || true)
    if [ -z "$LEFT" ]; then pass "killed stale sim processes"; else warn "processes survived --kill: $(echo "$LEFT" | tr '\n' ';')"; fi
  else
    warn "sim processes running (fine if a sim is intentionally up; --kill to remove; launch has kill_stale:=true)"
  fi
else
  pass "no stale gz sim / bridge / rsp / swerve_controller processes"
fi

# ---------------------------------------------------------------------------------------------
hdr "3. environment"
info "GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH:-<unset>}"
info "GZ_PARTITION=${GZ_PARTITION:-<unset>}"
info "GZ_IP=${GZ_IP:-<unset>}"
info "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset (0)>}"
info "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<unset (default)>}"
if [ -n "${GZ_SIM_RESOURCE_PATH:-}" ]; then
  case ":$GZ_SIM_RESOURCE_PATH:" in
    *"/sentry_sim/worlds:"*) pass "GZ_SIM_RESOURCE_PATH contains sentry_sim/worlds" ;;
    *) info "GZ_SIM_RESOURCE_PATH does not contain sentry_sim/worlds (sim.launch.py appends it itself)" ;;
  esac
fi
[ -n "${GZ_PARTITION:-}" ] && warn "GZ_PARTITION is set: gz CLI and the sim must share the same partition"
if [ -n "${DISPLAY:-}" ]; then info "DISPLAY=$DISPLAY"; else info "DISPLAY unset: use headless:=true (ogre2 needs a GL context; EGL headless rendering works without X)"; fi

# ---------------------------------------------------------------------------------------------
hdr "4. model (xacro -> URDF -> SDF)"
XACRO="$SHARE/urdf/sentry.urdf.xacro"
URDF=/tmp/sentry_diag.urdf
if [ -f "$XACRO" ] && have xacro; then
  if xacro "$XACRO" > "$URDF" 2>/tmp/sentry_diag_xacro.err; then
    pass "xacro expanded to $URDF ($(wc -c < "$URDF") bytes)"
    if have gz; then
      SDF=$(gz sdf -p "$URDF" 2>/tmp/sentry_diag_sdf.err)
      if [ -n "$SDF" ]; then
        echo "$SDF" | grep -E "<(link|joint|plugin|sensor) " | sed 's/^ */  /'
        NL=$(echo "$SDF" | grep -cE "<link ")
        NJ=$(echo "$SDF" | grep -cE "<joint ")
        NJC=$(echo "$SDF" | grep -c "JointController")
        NJP=$(echo "$SDF" | grep -c "JointPositionController")
        NS=$(echo "$SDF" | grep -cE "<sensor ")
        info "counts: links=$NL joints=$NJ JointController=$NJC JointPositionController=$NJP sensors=$NS"
        # NJC counts JointPositionController lines too (substring), so compare NJC-NJP against 8
        [ "$NL" -ge 10 ] && pass "links=$NL (expect >=10: base/turret, pitch, 4 steer, 4 wheel, odin1...)" || warn "links=$NL (expected >=10 incl. 8 wheel/steer)"
        [ $((NJC - NJP)) -eq 8 ] && pass "8 JointController plugins (4 steer + 4 wheel)" || warn "JointController plugins = $((NJC - NJP)) (expected 8)"
        [ "$NJP" -eq 1 ] && pass "1 JointPositionController (pitch_joint)" || warn "JointPositionController plugins = $NJP (expected 1)"
        for s in odin1_lidar odin1_imu; do
          if echo "$SDF" | grep -qE "<sensor name=['\"]$s['\"]"; then pass "sensor $s present"; else warn "sensor $s missing (with_odin1 default true?)"; fi
        done
        for j in fl_steer_joint fl_wheel_joint pitch_joint; do
          echo "$SDF" | grep -qE "<joint name=['\"]$j['\"]" || warn "joint $j missing from SDF"
        done
      else
        warn "gz sdf -p failed: $(head -3 /tmp/sentry_diag_sdf.err | tr '\n' ' ')"
      fi
    fi
  else
    warn "xacro failed: $(head -3 /tmp/sentry_diag_xacro.err | tr '\n' ' ')"
  fi
else
  warn "cannot expand model: xacro=$(have xacro && echo ok || echo missing), file=$XACRO"
fi
for w in arc_arena arc_2027_3v3 arc_sentry_tournament test_arena; do
  WF="$SHARE/worlds/$w.sdf"
  if [ -f "$WF" ]; then
    if have xmllint; then xmllint --noout "$WF" 2>/dev/null && pass "world $w.sdf is well-formed XML" || warn "world $w.sdf is NOT well-formed XML"; fi
    grep -q '<physics name="1ms" type="dart">' "$WF" && info "world $w.sdf: DART physics block present" || warn "world $w.sdf: expected explicit DART physics block"
  else
    warn "world file missing: $WF"
  fi
done

# ---------------------------------------------------------------------------------------------
hdr "5. Gazebo (live)"
SIM_UP=0
if have gz && timeout 5 gz topic -l >/tmp/sentry_diag_gztopics 2>/dev/null && [ -s /tmp/sentry_diag_gztopics ]; then
  SIM_UP=1
  pass "gz server reachable ($(wc -l < /tmp/sentry_diag_gztopics) gz topics)"
  info "--- gz model --list"; timeout 5 gz model --list 2>&1 | sed 's/^/  /'
  if timeout 5 gz model --list 2>/dev/null | grep -q sentry; then
    pass "model 'sentry' spawned"
    info "--- gz model -m sentry -l (links)";  timeout 5 gz model -m sentry -l 2>&1 | grep -E "Link \[|Name:|name" | sed 's/^/  /' | head -40
    info "--- gz model -m sentry -j (joints)"; timeout 5 gz model -m sentry -j 2>&1 | grep -E "Joint \[|Name:|name|Type" | sed 's/^/  /' | head -60
  else
    warn "model 'sentry' not in gz model --list (spawn failed? check ros_gz_sim create output)"
  fi
  info "--- gz topics of interest"
  grep -E "odin1|swerve|gimbal|odom|joint" /tmp/sentry_diag_gztopics | sed 's/^/  /'
  for t in /odin1/lidar/points /odin1/imu /odom /joint_states /clock; do
    grep -qx "$t" /tmp/sentry_diag_gztopics && pass "gz topic $t exists" || warn "gz topic $t missing"
  done
  info "--- gz topic -i -t /odin1/lidar/points"
  timeout 5 gz topic -i -t /odin1/lidar/points 2>&1 | sed 's/^/  /' | head -12
  if timeout 5 gz topic -i -t /odin1/lidar/points 2>/dev/null | grep -q "Publishers"; then pass "/odin1/lidar/points has a publisher (Sensors system + ogre2 OK)"; else warn "/odin1/lidar/points has no publisher (Sensors system / rendering failed? try headless:=true)"; fi
else
  info "no Gazebo server reachable (gz topic -l failed): skipping live gz checks"
fi

# ---------------------------------------------------------------------------------------------
hdr "6. ROS (live)"
if have ros2 && [ "$SIM_UP" = 1 ]; then
  ROSTOPICS=$(timeout 8 ros2 topic list 2>/dev/null)
  if [ -n "$ROSTOPICS" ]; then
    for t in /odin1/cloud_raw /robot/odometry /joint_states /wheel_odom; do
      if echo "$ROSTOPICS" | grep -qx "$t"; then
        info "--- ros2 topic hz $t"
        HZ=$(timeout 6 ros2 topic hz "$t" --window 20 2>&1 | head -3)
        echo "$HZ" | sed 's/^/  /'
        if echo "$HZ" | grep -q "average rate"; then pass "$t publishing: $(echo "$HZ" | grep -m1 'average rate' | sed 's/^ *//')"; else warn "$t exists but nothing received in 6 s"; fi
      else
        warn "ROS topic $t not listed (gazebo_bridge.yaml / node not running?)"
      fi
    done
    info "--- tf2_echo odom lidar"
    TF=$(timeout 5 ros2 run tf2_ros tf2_echo odom lidar 2>&1 | head -8)
    echo "$TF" | sed 's/^/  /'
    if echo "$TF" | grep -q "Translation"; then pass "tf odom -> lidar resolves"; else warn "tf odom -> lidar not available (check /tf from gz bridge and robot_state_publisher)"; fi
    if echo "$ROSTOPICS" | grep -qx "/swerve/state"; then pass "/swerve/state present (swerve_controller running)"; else warn "/swerve/state missing (swerve_controller not running?)"; fi
  else
    warn "ros2 topic list returned nothing (daemon / RMW problem; try 'ros2 daemon stop')"
  fi
else
  info "skipping ROS live checks (sim not up or ros2 missing)"
fi

# ---------------------------------------------------------------------------------------------
hdr "summary"
NW=0
for r in "${RESULTS[@]}"; do
  echo "  $r"
  case "$r" in WARN*) NW=$((NW+1)) ;; esac
done
echo
echo "  ${#RESULTS[@]} checks, $NW warnings"
[ "$NW" -eq 0 ] && exit 0 || exit 1
