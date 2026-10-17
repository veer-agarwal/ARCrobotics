#!/usr/bin/env bash
# One-click launcher for the Odin1 Gazebo sim on the Jetson.
# Pulls the branch, builds, runs tests, then opens three windows:
#   1) the sim   2) the check   3) teleop
#
# Options (env vars):
#   SKIP_TESTS=1   skip ./scripts/run-sim.sh test
#   WAIT_SECS=30   seconds to wait for the sim before starting check/teleop (default 20)

REPO="$HOME/controls_odin1_nav"
BRANCH="odin1-gazebo-sim"
WAIT_SECS="${WAIT_SECS:-20}"

fail() { echo; echo "ERROR: $1"; read -rp "Press Enter to close"; exit 1; }

# First run: create a desktop icon that points back to this script
SCRIPT="$(readlink -f "$0")"
ICON="$HOME/Desktop/odin1-sim.desktop"
if [[ ! -f "$ICON" ]]; then
  mkdir -p "$HOME/Desktop"
  cat > "$ICON" <<EOF
[Desktop Entry]
Type=Application
Name=Start Odin1 Sim
Exec=gnome-terminal --title=Odin1-Startup -- bash -c "$SCRIPT"
Icon=applications-science
Terminal=false
EOF
  chmod +x "$ICON"
  gio set "$ICON" metadata::trusted true 2>/dev/null
  echo "Desktop icon created: $ICON"
fi

cd "$REPO" || fail "Repo not found at $REPO"

# Pick a terminal emulator
if command -v gnome-terminal >/dev/null; then
  open_term() { gnome-terminal --title="$1" -- bash -c "cd '$REPO' && $2; echo; read -rp 'Press Enter to close'"; }
elif command -v xterm >/dev/null; then
  open_term() { xterm -T "$1" -e bash -c "cd '$REPO' && $2; echo; read -rp 'Press Enter to close'" & }
else
  fail "No gnome-terminal or xterm found"
fi

echo "== Updating $BRANCH =="
if [[ -n "$(git status --porcelain)" ]]; then
  echo "Local changes found, skipping checkout/pull so nothing gets overwritten."
else
  git checkout "$BRANCH" || fail "Could not checkout $BRANCH"
  git pull || echo "git pull failed (offline?), using local copy"
fi

echo "== Building =="
./scripts/run-sim.sh build || fail "Build failed"

if [[ "$SKIP_TESTS" != "1" ]]; then
  echo "== Running tests =="
  if ! ./scripts/run-sim.sh test; then
    read -rp "Tests failed. Launch anyway? [y/N] " ans
    [[ "$ans" =~ ^[Yy]$ ]] || fail "Stopped after failed tests"
  fi
fi

echo "== Launching sim =="
open_term "Odin1 Sim" "./scripts/run-sim.sh sim"

echo "Waiting ${WAIT_SECS}s for the sim to come up..."
sleep "$WAIT_SECS"

open_term "Odin1 Check" "./scripts/run-sim.sh check"
open_term "Odin1 Teleop" "./scripts/run-sim.sh teleop"

echo
echo "All up. Gimbal pitch:  ./scripts/run-sim.sh pitch 0.3"
echo "Container shell:       ./scripts/run-sim.sh shell"
exec bash
