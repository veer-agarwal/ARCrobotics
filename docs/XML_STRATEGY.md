# XML Sentry match strategy

Match Autonomy runs `sentry_tree`, an ArcSim-owned BehaviorTree.CPP v3 executor.
The strategy is [sentry_match.xml](../simulation/sentry_sim/behavior_trees/sentry_match.xml).
This replaces the simulation's Python mission-policy/dispatcher pair. Nav2
retains its separate navigation behavior tree, planners, controller and safety
chain. The pinned production Controls repository is unchanged.

## Run it

From a host terminal at the repository root, with the simulation stopped:

```sh
bash scripts/build_xml_strategy.sh
./arc
```

The build script uses the existing image and workspace, installs the C++
executor and XML, and runs the three focused strategy test suites. On sudo-only
hosts it prompts in that terminal. No new host packages are required. Clean
image builds explicitly install `ros-humble-behaviortree-cpp-v3`; existing
Nav2-equipped images already contain this dependency.

In the dashboard select **Match Autonomy**, start the simulation, and start
the match. Robot movement is simulated. At the current reference thresholds,
HP 25 requests retreat, and HP 100 requests healthy-match patrol when heat
is within its limit. Match stop cancels motion. The dashboard shows mission,
action mode, XML filename, and the running node path from `/behavior/state`.

## The tree owns the strategy

```text
Referee and clock valid?
├─ No → cancel motion; publish waiting/stale/duplicate-source reason
└─ Yes → match running?
          ├─ No → cancel motion; standby and clear action-failure latch
          └─ Yes → action executor healthy?
                    ├─ No → cancel motion; latch FAULT_ACTION
                    └─ Yes → HP and heat healthy?
                              ├─ No → navigate to team home, then hold
                              └─ Yes → repeat patrol; scan gimbal concurrently
```

Every `WhileDoElse` condition is reevaluated on every tick. Switching a branch
halts the old branch first. This matters for immediate low-HP interruption,
match stop and lost referee/clock input. The executor ticks at 10 Hz wall time
by default. Its freshness checks use steady wall time; navigation execution
deadlines and gimbal phase use simulation time. The test referee heartbeat
uses wall time so slow physics does not create fictitious referee dropouts.

The XML owns:

- Match phase and remaining-time conditions.
- HP/heat thresholds (normalized HP minimum 63; heat maximum 350).
- Referee and simulation-clock freshness limits.
- Priority and branch structure, including stop versus retreat versus patrol.
- Waypoint sequence, home poses, pose frames and action deadlines.
- Once-per-waypoint spins and gimbal sweep amplitude/period.

All default poses are explicitly simulation test-arena poses. When a selected
deployment supplies red/blue home and objective poses, launch generates an
XML copy with those named poses. Named `patrol_*` goals replace the default
patrol circuit; otherwise the objective is its single destination. Thresholds
and control flow remain in the source XML. Generated XML lives in the run's
temporary launch directory; edit the source or deployment, not that copy.

Simulation HP uses whole numbers from 0 to 100, starting at 100. The retreat
boundary preserves the old 250/400 ratio (62.5%): HP 0–62 requests retreat,
and HP 63–100 permits patrol when the match and heat conditions also pass.
Dashboard and server inputs reject HP outside this range. Heat/ammo units
are unchanged. The Navigation validation policy receives the same normalized
HP threshold as a simulation parameter override; its production source is
unchanged. Restart the simulation after changing scales; old running processes
and historical logs may still contain HP on the previous 0–400 scale.

## Extend it

Changing thresholds, reordering existing actions, adding waypoints or composing
new subtrees from registered nodes requires only editing XML and restarting
the simulation. C++ does not need rebuilding for those edits. The current file
uses BehaviorTree.CPP v3 XML, with `SentryMatch`, `HealthyMatch`, `Patrol`, and
`Retreat` subtrees. It is distinct from Nav2's navigation XML.

| Node | Purpose | Main inputs |
|---|---|---|
| `InputsValid` | Detect missing/stale/duplicate referee or mission sources and stalled clock | `timeout_s`, `clock_timeout_s`; outputs `fault` |
| `MatchRunning` | Check match phase and allowed remaining time | `progress`, `minimum_remaining_s`, `maximum_remaining_s` |
| `RobotHealthy` | Check HP and heat | `minimum_hp`, `maximum_heat` |
| `ActionHealthy` | Test whether an action failure is latched | none |
| `TeamIs` | Select home for the received team | `team` |
| `Mission` | Publish the selected symbolic mission | `state` |
| `Stop` | Cancel pending/active actions and report a stop reason | `mission` |
| `Navigate` | Asynchronous Nav2 `NavigateToPose` request | `goal`, `frame`, `x`, `y`, `yaw`, `mode`, `timeout_s` |
| `Spin` | Asynchronous Nav2 `Spin` request | `goal`, `yaw`, `timeout_s`, `once` |
| `Hold` | Stay at the reached destination until the branch changes | none |
| `Sweep` | Scan while its concurrent branch is active | `period_s`, `yaw_deg`, `pitch_deg` |

Distances are metres. `Navigate.yaw` and `Spin.yaw` are radians; Sweep uses
explicit degree ports. `once=true` skips a spin after its first successful
execution during that node's lifetime. XML node `name` attributes identify
branches in dashboard telemetry. `Sequence`, `Parallel`, `Repeat`, and
`WhileDoElse` are provided by BehaviorTree.CPP.

A new capability such as target-selection memory or an authorized shooting
action needs a reusable C++ node and tests, followed by registration in
`include/sentry_sim/strategy.hpp`. Keep ROS transport in `src/sentry_tree.cpp`.
The XML should express the strategy, not embed opaque blocks of Python/C++.
New primitives require rebuilding; their arrangement and parameters do not.

For direct ROS launch, `behavior_tree:=/arc/path/to/custom.xml` selects a
different strategy. This argument is passed through the combined launch too.
Custom trees must keep stop/freshness guards and exclusive motion ownership.
Unknown node types or invalid required ports fail startup/ticking and shut
down the simulation through the launch lifecycle.

## Motion ownership and failure handling

Match Autonomy has one `/mission/state` publisher: the XML executor. The old
production mission manager and operator-goal relay are omitted in this mode.
Manual dashboard goals are rejected and their controls hidden. Navigation mode
continues to offer the production operator-goal interface and its existing
validation policy node. Auto-aim retains gimbal ownership in combined scenarios;
the XML sweep publishes no aim commands there.

The executor serializes Navigate and Spin in one action lane. When a branch
is halted, the executor requests cancellation and waits for the old action's
terminal result before sending a replacement. A goal accepted after its branch
was halted is still canceled. Rejection, action failure, server/response timeout,
or unconfirmed cancellation latches a fault; a timeout never releases the lane
while an old action might still be running. Match standby followed by Start
clears the action fault, but cannot bypass an unresolved old action.

The executor exposes `/mission/state` and retained JSON `/behavior/state`,
including `mission`, `mode`, `goal`, `detail`, `tree`, `config`, `engine`, and
`active_nodes`. It does not publish raw chassis velocity. Nav2, the simulated
MCU adapter, obstacle-cloud watchdog, and motor model remain in the command
path. Current conservative speed limits are unchanged.

## Verification and scope

The installed executor compiled in the lab's ROS Humble image. All three
focused container test suites passed: twelve deterministic XML policy/action
scenarios, deployment-pose overlay tests, and a real ROS action transport test
in an isolated DDS domain. Transport tests cover health preemption, waiting
for cancellation before replacements, stale-state stop, rejection without
retry spam, and cancellation of late acceptance. These tests do not move a
Gazebo robot or connect to physical hardware.

On 2026-11-05, before HP normalization, the operator reported successful Gazebo
patrol, HP-100 retreat, and HP-400 patrol resumption on the former 0–400 scale,
with the XML filename and running branches
visible. The supplied dashboard text independently confirms
`APPROACH_OBJECTIVE`, `spin`, and acceptance of `patrol_0_spin`, with scanning
running alongside the patrol branch. This is operator-reported interactive
verification, not an agent-observed trajectory or quantitative acceptance
report. Match-end stopping, heat-triggered retreat, goal accuracy and timing
still require live verification before reporting a complete match pass.

This is an extensible autonomous navigation/health strategy, not a completed
competition strategy. Real image detection, tactical enemy selection, official
damage/ammunition/heat rules, death/respawn, resupply and automatic firing
authorization are not implemented by this migration. The optional shooter
remains manually triggered. Those capabilities need explicit interfaces and
acceptance criteria before adding strategy branches.
