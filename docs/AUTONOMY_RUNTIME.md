# Jetson autonomy runtime audit — 2026-10-22

This is a historical runtime audit. Match Autonomy subsequently migrated its
policy/dispatcher to [XML strategy](XML_STRATEGY.md); lab GPU and timing results
are recorded in the [lab audit](LAB_PERFORMANCE_AUDIT.md).

The existing `jetson_autonomy.yaml` scenario now has two runtime profiles. No production repository, cloud algorithm, Nav2 algorithm, safety limit, or chassis algorithm is modified. No scenario or launch wrapper is added.

## What starts when

1. `./arc`: `arc` execs `python3 -m arc_sim.cli`, which starts `arc_sim.launcher`'s local HTTP server and opens the dashboard browser. Its controller and sudo maintenance threads do not start ROS or Gazebo. An already-running container is merely observed.
2. Selecting Jetson autonomy: browser selection and scenario/scene/key metadata requests only; no production stack starts.
3. Start Simulation: the launcher creates `./arc up ... --detach --source-mode ...`, optionally with the selected autonomy profile. `cli.start` checks dependencies/build/GPU/Docker access, starts Docker Compose's `arc-sim` container, and runs `ros2 launch sentry_sim sim.launch.py`. Gazebo and the ROS stack start here, before any goal. Readiness gates wait for clock, required topics, odometry, LiDAR, map, and active Nav2. Then ArcSim starts the virtual MCU, the unchanged production MCU adapter, and dashboard bridge. These are ordered readiness phases, not all launched on goal submission.
4. Send Default Goal (currently X=1.2, Y=-0.7, yaw=0): browser POST `/api/control` → launcher proxy → dashboard bridge POST `/goal` → `/goal_pose` → production `foxglove_nav_goal.py` → Nav2 `NavigateToPose` action. No new OS process is needed. Planning, controller and behavior-tree work increase in already-running nodes. Previously `bt_navigator` also subscribed directly to `/goal_pose`, causing duplicate action submission and immediate preemption; its native pose subscription is now remapped away from the validated production relay's input.

## Real process tree

The original process arguments and PID/PPID relationships are saved in `diagnostics/baseline-idle.json` and `baseline-goal.json`.

```text
./arc / Python launcher (+ browser)
  ./arc up ... --detach             [returns after readiness]
    sudo env ... docker compose run --name arc-sim ...
      docker-init
        ros2 launch sentry_sim sim.launch.py
          gz sim -r -s --headless-rendering test_arena.sdf
          robot_state_publisher
          parameter_bridge
          swerve_controller.py
          wheel_odometry.py                  [validation diagnostic]
          obstacle_cloud_filter              [production]
          controller_server, smoother_server, planner_server
          behavior_server, bt_navigator, waypoint_follower
          velocity_smoother, collision_monitor
          odin_cloud_restamper                [production safety time interface]
          navigation_lifecycle_manager
          navigation_activation_gate         [exits after activation]
          mapping_cloud_filter                [production]
          calibrated_octomap_server           [production]
          mapping_occupancy_relay              [production, /map]
          nav_odometry_qos                    [transport compatibility]
          simulated_odin_localization_output  [explicit ideal device emulation]
          planar_robot_frame                  [production localization consumer]
          foxglove_nav_goal                   [production goal validator/relay]
          mission_manager                    [validation only]
          arc_clock_throttle                  [practice only]
        ROS CLI daemon
        virtual MCU                          [late service]
        production mcu_velocity_adapter.py    [late service]
        arc_dashboard_bridge                 [late telemetry/goal service]
```

Gazebo model spawning, world waiting, readiness ROS CLI probes, and xacro are transient processes. The container has no Gazebo GUI or RViz until requested in Visual mode; Headless mode still renders the GPU LiDAR and any explicitly enabled camera.

## Required versus unnecessary

| Component | Basic goal demo | Decision |
|---|---|---|
| Production obstacle filter | Required: obstacle/clearing clouds, Nav2 and safety inputs | Retained unchanged |
| Production mapping filter + OctoMap + occupancy relay | Required: live `/map`; no preloaded replacement map exists here | Continuous mapping retained unchanged |
| Cloud restamper | Required production collision-monitor time interface | Retained |
| Odin output emulator + planar robot frame + odometry QoS relay | Required localization/TF and reliable Nav2 odometry | Retained; this is ideal simulated Odin output, not physical Odin SLAM |
| Nav2 controller, planner, behavior tree, lifecycle, smoothing, collision monitor | Required production navigation/control/safety chain | Retained |
| Nav2 waypoint follower/smoother server | Not exercised by a single pose goal, but part of the production lifecycle set | Retained rather than copying/editing production node/lifecycle lists |
| Production MCU adapter + virtual MCU + simulated swerve controller | Required real command/protocol path into simulated chassis | Retained |
| Mission manager | No referee state/mission goal dispatcher; waits for state, does not drive this demo | Omitted in practice; retained in validation |
| Operator camera | No autonomy consumer; 640×480 at 30 Hz rendering, ROS transport and dashboard JPEG work | Omitted in practice; retained in validation |
| Wheel-odometry/error comparison | `/wheel_odom` and `/odom_error` had zero subscribers; neither supplies production planar odometry | Omitted in practice; retained in validation |
| CV / autoaim / serial gimbal / shooting / referee / recording | Not enabled in the original Jetson autonomy scenario | No such software process to remove; do not attribute their cost to this scenario |
| Dashboard bridge | Needed for map/pose view and goal submission | Retained; clock load reduced, polling avoids repeated Docker probes |
| Two LiDAR filters | Different production outputs/policies: mapping versus obstacles/clearing | Not duplicate processing to remove |
| ROS clock at every physics step | Fans out to every simulated-time node, including idle nodes | Practice uses standard `topic_tools throttle`, at most 100 Hz wall-clock delivery; original stamps retained |

## Profiles and fidelity

Use the dashboard's **Autonomy Practice** choice for the existing Jetson autonomy scenario, or:

```sh
./arc up scenarios/jetson_autonomy.yaml --detach --autonomy-profile practice
```

Practice preserves the world's original 1 ms physics step, sensor rates, simulated time scale, production mapping/cloud processing, localization consumers, collision monitoring, command limits, MCU protocol, and 100 Hz simulated chassis controller. The lighter configuration omits unrelated optional work and bounds ROS clock delivery; it does not claim full engineering validation. A coarser 2 ms step was investigated but is not adopted because its live acceptance could not be completed.

For the original full configuration:

```sh
./arc up scenarios/jetson_autonomy.yaml --detach --autonomy-profile validation
```

CLI default, `./arc check --autonomy`, and local Controls verification remain validation. Reset Scenario preserves the selected profile. The full camera, mission manager, wheel diagnostics, unthrottled clock, and 1 ms world physics remain available. Both profiles use the corrected single goal route. Restart an already-open `./arc` launcher to load the updated Python and page.

## Live measurements and limits

100% CPU is one core, not the whole 12-core Jetson. CPU is measured from `/proc` process-time deltas for the `arc-sim` container. RTF is Gazebo's simulation-time delta divided by its real-time delta over roughly 20 seconds, rather than averaging noisy instantaneous factors. Raw Gazebo statistics and all process rows are saved beside each JSON file. The Jetson was in MAXN, with observed CPU clocks at 2201 MHz, no swap use, and NVIDIA Tegra Orin rendering confirmed in Ogre's log (the EGL probe warnings did not mean software rendering).

| Configuration | Idle CPU | Idle RTF | Diagnostic goal CPU | Diagnostic goal RTF |
|---|---:|---:|---:|---:|
| Original 1 ms, camera + mission, full-rate clock | 754.96% | 0.423 | 738.39% | 0.363 |
| Intermediate 1 ms, camera/mission off, 100 Hz ROS clock, wheel diagnostic still on | 464.18% | 0.477 | 503.25% | 0.502 |

The measured diagnostic goal was (-0.99, 0.5), yaw=0, from the scenario spawn; it differs from the dashboard default (1.2, -0.7). The intermediate diagnostic goal succeeded in the live log. That comparison shows 31.8% lower goal CPU and 38.2% higher RTF, but still only half real time. It measures the combined configuration changes, not separately isolated camera/mission/clock savings. Short sequential samples on a shared interactive desktop have background-load variation; the intermediate idle sample overlapped offline tests.

The actual dashboard-default-goal measurement is still pending. The final practice acceptance and dashboard-default-goal measurement were interrupted when the active scenario changed to `long_range_duel`. Final code additionally omits the unused wheel diagnostic and fixes duplicate goal routing; no final-configuration CPU/RTF claim is made before rerunning it. Incomplete acceptance data is under `runs/practice-acceptance-20261022`, not a passing result.

A separate live bridge polling comparison on `long_range_duel` measured 25 requests per version: mean latency 301 ms → 66 ms, Docker/status probes 25 → 5, maximum latency 656 ms → 305 ms. Both versions used the same bridge. This measures the server polling path, not browser frame rate. Background tabs now stop status/live polling; overlapping status polls are suppressed. ROS safety watchdogs and command leases remain independent.

## Code verification

111 focused backend, scenario, dashboard-state and production-contract tests passed. Python compilation, JavaScript syntax and staged whitespace checks passed. Production dependency working trees were clean when inspected.

The 244-test pre-push suite reported one failure and three errors in intermittent launcher HTTP/startup paths, including cascading failures within the three-signal shutdown test. It is not a clean full-suite result. After the final completion/shutdown bookkeeping adjustment, targeted interrupted-start, three-signal shutdown and failed-bridge checks passed. Twenty consecutive repetitions of the failed-bridge/status test then passed (116 seconds). Full-suite stability and the final uninterrupted Jetson default-goal acceptance remain outstanding; this branch is reviewable work, not engineering qualification.
