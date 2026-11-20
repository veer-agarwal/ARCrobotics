#!/usr/bin/env bash
# Entrypoint of the ArcSim container. Sources ROS 2, ros_gz (built from source
# on arm64) and the ArcSim workspace, then runs the command.
#
#   entry.sh build          build simulation/ and the CV packages into /arc/workspace
#   entry.sh test           run both simulator packages' unit tests (no Gazebo)
#   entry.sh COMMAND...     run COMMAND in the built workspace
set -eo pipefail

source /opt/ros/humble/setup.bash
if [[ -f /opt/ros_gz/install/setup.bash ]]; then
    source /opt/ros_gz/install/setup.bash
fi

workspace=/arc/workspace
# Reject copied native build products before sourcing or reusing their cache.
python3 - "$workspace" "${1:-}" <<'ARCHCHECK'
import pathlib, platform, struct, sys
root, action = pathlib.Path(sys.argv[1]), sys.argv[2]
arch = platform.machine()
expected = {'x86_64': 62, 'aarch64': 183}.get(arch)
if expected is None:
    raise SystemExit(f'Unsupported container architecture: {arch}')
marker = root / '.arc-architecture'
if marker.exists() and marker.read_text().strip() != arch:
    raise SystemExit('Workspace belongs to another architecture. Select a fresh ARC_WORKSPACE_DIR; do not copy x86 builds to Jetson.')
if not marker.exists():
    for binary in (root / 'install').rglob('*'):
        if not binary.is_file():
            continue
        with binary.open('rb') as handle:
            header = handle.read(20)
        if len(header) == 20 and header[:4] == b'\x7fELF':
            machine = struct.unpack('<H' if header[5] == 1 else '>H', header[18:20])[0]
            if machine != expected:
                raise SystemExit(f'Foreign-architecture binary: {binary}. Select a fresh ARC_WORKSPACE_DIR.')
    if action in ('build', 'build-controls'):
        root.mkdir(parents=True, exist_ok=True)
        marker.write_text(arch + '\n')
ARCHCHECK
build_jobs="${ARC_BUILD_JOBS:-2}"
if [[ ! "$build_jobs" =~ ^[1-9][0-9]*$ ]] || [[ "$build_jobs" -gt 64 ]]; then
    echo "ARC_BUILD_JOBS must be an integer from 1 to 64" >&2; exit 1
fi
export CMAKE_BUILD_PARALLEL_LEVEL="$build_jobs" MAKEFLAGS="-j$build_jobs"
# The packages ./arc builds: ArcSim's simulator packages, and from CV_Detection
# only what they need (the messages and yolo_cpp's tracker, processor and solver).
base_paths=(/arc/simulation /deps/CV_Detection/cv_auto_aim_interfaces /deps/CV_Detection/yolo_cpp)

base_paths+=(/deps/controls_odin1_nav/ros_ws/src/ultraviolet_odin1_nav
             /deps/controls_odin1_nav/ros_ws/src/ultraviolet_referee_sim
             /deps/controls_odin1_nav/ros_ws/src/ultraviolet_mission_manager
             /deps/controls_odin1_nav/ros_ws/src/rm_decision_interfaces)

case "${1:-}" in
    build)
        if ! command -v gz >/dev/null 2>&1; then
            echo "This image has no Gazebo Harmonic. Rebuild it: ./arc bootstrap --rebuild" >&2
            exit 1
        fi
        cd /arc
        shooter=OFF
        [[ "${2:-}" != --shooter ]] || shooter=ON
        colcon --log-base "${workspace}/log" build --executor sequential \
            --build-base "${workspace}/build" --install-base "${workspace}/install" \
            --symlink-install --base-paths "${base_paths[@]}" \
            --packages-up-to sentry_autoaim_sim ultraviolet_odin1_nav ultraviolet_mission_manager ultraviolet_referee_sim \
            --cmake-args -DBUILD_TESTING=OFF -DARC_BUILD_SHOOTER="${shooter}" -DYOLO_CPP_ENABLE_NATIVE_TENSORRT=OFF
        touch "${workspace}/.arc-sim-source-built"
        exit 0
        ;;
    build-controls)
        shift
        source "${workspace}/install/setup.bash"
        for package in "$@"; do
            case "$package" in
                ultraviolet_odin1_nav|ultraviolet_mission_manager|ultraviolet_referee_sim|rm_decision_interfaces) ;;
                *) echo "Invalid Controls package: $package" >&2; exit 1 ;;
            esac
        done
        [[ "$#" -gt 0 ]] || exit 0
        exec colcon --log-base "${workspace}/log" build --executor sequential \
            --build-base "${workspace}/build" --install-base "${workspace}/install" \
            --symlink-install --base-paths "${base_paths[@]}" \
            --packages-select "$@" --cmake-args -DBUILD_TESTING=OFF
        ;;
    test)
        source "${workspace}/install/setup.bash"
        export CV_DETECTION_DIR=/deps/CV_Detection
        export SENTRY_DEPLOYMENT_PROFILE=/deps/controls_odin1_nav/config/deployments/shanghai_sentry.yaml
        cd /arc/simulation/sentry_sim
        python3 -m pytest -q -p no:cacheprovider test/test_*.py
        python3 test/check_model.py
        cd /arc/simulation/sentry_autoaim_sim
        exec python3 -m pytest -q -p no:cacheprovider test/test_*.py
        ;;
esac

if [[ ! -f "${workspace}/install/setup.bash" ]]; then
    echo "The ArcSim workspace is not built. Run: ./arc bootstrap" >&2
    exit 1
fi
source "${workspace}/install/setup.bash"
exec "$@"
