# XML Sentry match strategy

Match Autonomy runs `sentry_tree`, an ArcSim-owned BehaviorTree.CPP v3 executor.
The strategy is two files:
[sentry_match.xml](../simulation/sentry_sim/behavior_trees/sentry_match.xml)
(guards, actions and poses) and
[sentry_rules.xml](../simulation/sentry_sim/behavior_trees/sentry_rules.xml)
(the rule boxes that choose an action). This replaces the simulation's Python mission-policy/dispatcher pair. Nav2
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
HP 100 requests retreat, and HP 400 requests healthy-match patrol when heat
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
                    └─ Yes → evaluate the rule boxes (sentry_rules.xml)
                              ├─ patrol → repeat patrol; scan gimbal concurrently
                              ├─ retreat_home → navigate to team home, then hold
                              └─ hold_position → cancel motion; hold in place
```

Every `WhileDoElse` condition is reevaluated on every tick. Switching a branch
halts the old branch first. This matters for immediate low-HP interruption,
match stop and lost referee/clock input. The executor ticks at 10 Hz wall time
by default. Its freshness checks use steady wall time; navigation execution
deadlines and gimbal phase use simulation time. The test referee heartbeat
uses wall time so slow physics does not create fictitious referee dropouts.

The XML owns:

- Match phase and remaining-time conditions.
- The rule boxes and their thresholds (defaults: HP below 252 of 400 or heat above 350
  retreats home; otherwise patrol).
- Referee and simulation-clock freshness limits.
- Priority and branch structure, including stop versus the rule-chosen action.
- Waypoint sequence, home poses, pose frames and action deadlines.
- Once-per-waypoint spins and gimbal sweep amplitude/period.

All default poses are explicitly simulation test-arena poses. When a selected
deployment supplies red/blue home and objective poses, launch generates an
XML copy with those named poses. Named `patrol_*` goals replace the default
patrol circuit; otherwise the objective is its single destination. Thresholds,
rules and control flow remain in the source XML; the rules file has no poses
and is never rewritten. Generated XML lives in the run's
temporary launch directory; edit the source or deployment, not that copy.

Simulation HP is real competition HP: whole numbers from 0 to 400, starting
at 400 (the Sentry's HP in ARCC Season 2). The referee's `current_hp` reaches
the tree unscaled. The default rules send HP 0–251 home (`hp lt 252`, 63 % of
full health, as the earlier `hp lt 63` was of 100), and HP 252–400 permits
patrol when the match and heat conditions also pass. Dashboard and server
inputs reject HP outside 0–400. Heat/ammo units are unchanged. The Navigation
validation policy receives the same threshold, 252, as a simulation parameter
override; its production source is unchanged.

The scale is `SENTRY_MAX_HP` in `sentry_sim/health.py` and `kSentryMaxHp` in
`strategy.hpp`. From 2026-11-05 (7eb9f0f) to 2026-11-11 HP was normalized to 0–100; a
rules file from then says `stat hp (0-100)` in its header. Its hp values are
not converted: `sentry_tree` logs a warning when it loads one, and the dashboard
says so on import. Multiply them by 4 to keep their meaning.

## Rule boxes

`sentry_match.xml` ticks `EvaluateRules` only after the referee, clock, match
and action-failure guards pass. These safety guards are not part of the rules
and the rules cannot change them. `EvaluateRules` ticks the separate rules tree,
which records one action. The `RuleAction` subtree then runs the branch for
that action. A changed action halts the old branch, and cancels its Nav2 goal,
before the new branch starts; this is the same `WhileDoElse` halt that HP
changes used before. The rule that decided and its action are reported as
`rule` and `action` in `/behavior/state`.

Boxes are checked top to bottom, and the first box whose condition holds
decides. The last entry is a default `Decide`, so every tick has one action:

```xml
<WhileDoElse name="Low health retreat">
  <CompareStat subject="self" stat="hp" op="lt" value="252"/>
  <Decide name="Low health retreat" action="retreat_home"/>
  <!-- next box, or the default: -->
  <Decide name="Default" action="patrol"/>
</WhileDoElse>
```

To AND several conditions in one box, put the `CompareStat` nodes in a
`Sequence` as the first child. For OR, add another box. The loader accepts only
this shape. It rejects other nodes (motion, `Stop`, `Fallback`, timers),
`SubTree` and `include` elements, a document with any tree other than `Rules`,
and a `Decide` action that `RuleAction` does not dispatch. It checks every port
when the rules load, so a bad box stops startup instead of the running match.

| Stat | Source | Range |
|---|---|---|
| `hp` | `/robot_status` current HP, real HP | whole number 0–400 |
| `heat` | `/robot_status` shooter heat | whole number 0–65535 |
| `ammo` | `/arc/referee/ammo`, the dashboard's manual simulation value | whole number 0–65535 |

`subject` must be `self`. `op` is `lt`, `le`, `eq`, `ge` or `gt`. The ammo
value is retained and published only on change, so it has no freshness check.
It is unknown until a sample arrives from exactly one publisher, and an
unknown value never satisfies a condition. `/behavior/state` reports it as
`ammo` (`null` while unknown).

These stats are not wired and are rejected: `points` (no referee score),
`attacked` (the fake referee has no damage model) and `time_left` (the fake
referee publishes a constant 180 s in Match Autonomy). Other subjects (allies,
enemies, outposts, bases) are rejected: the fake referee's `/all_robot_hp`
values are fixed, and `sentry_tree` does not subscribe to it.

| Action | Mission | Behavior |
|---|---|---|
| `patrol` | `APPROACH_OBJECTIVE` | Repeat the patrol circuit with spins; scan concurrently |
| `retreat_home` | `RECOVER_HOME` | Navigate to the team home, then hold |
| `hold_position` | `HOLD_POSITION` | Cancel motion and stay in place |

`FAULT_RULES` is a fail-safe stop. It is reached only if the rules tree fails
to decide, which the loader prevents. The dashboard prints mission labels as
text, and `check_autonomy.py` waits only for `APPROACH_OBJECTIVE` and
`RECOVER_HOME`, which the default rules still produce.

Known gap: a box has no minimum hold time (hysteresis). A value that crosses a
threshold back and forth switches the action on every crossing. Each switch
cancels and replaces the Nav2 goal through the action lane, so it is safe but
can repeat goals. Simulated HP changes only when an operator sets it.

The rules are loaded from the `rules_file` parameter, by default the installed
`sentry_rules.xml`. A non-empty `rules_xml` launch parameter replaces that file.
A custom match tree without `EvaluateRules` ignores both.
[The earlier single-file tree](../simulation/sentry_sim/test/fixtures/sentry_match_before_rules.xml)
is kept as a test fixture. `test_strategy` checks that the default rules
send the same goals and missions as that tree, for every HP value, boundary
heat values, both teams, and a long sequence of random inputs and faults.

### Replace the rules while the simulation runs

Match Autonomy starts `sentry_tree` with `allow_live_reload:=true`. This
parameter is read-only at runtime, so a running caller cannot enable reload.
Set the `rules_xml` parameter to a complete rules document to replace the live
rules. From a second terminal in the simulation container:

```sh
ros2 param set /sentry_behavior rules_xml "$(python3 -c 'import json, sys; print(json.dumps(open(sys.argv[1]).read()))' my_rules.xml)"
```

`ros2 param set` parses its value as YAML, and an XML comment that contains
`: ` fails that parse before the request is sent. The JSON string above is
valid YAML for any file. A service client, such as the dashboard, sends the
text unchanged.

- The node loads and checks the whole document first. If the document is
  invalid, the set is rejected with the loader's reason, and the old rules
  keep running.
- A document identical to the live one is a no-op: the set succeeds, and the
  revision stays the same.
- A different document takes effect on the next tick (0.1 s at 10 Hz). The
  match tree is not restarted. The Nav2 goal changes only if the new rules
  choose a different action. Then the `RuleAction` branch change cancels the
  old goal, and the action lane waits for its final result before it sends
  the new goal, as for an HP change. If the action stays the same, the
  current goal, the patrol position and the once-only spins continue.
- Set `rules_base_revision` in the same atomic call to reject the change if
  another replacement came first: the reason is `rules changed: the live
  revision is N`. The dashboard uses this check.
- Live rules are not saved by the node. A restart loads `rules_file` again. The
  dashboard keeps each version it applied under `runs/<id>/rules/`, and its
  **Save as default** writes `sentry_rules.xml` ([Dashboard](DASHBOARD.md#editing-the-rule-boxes)).

`/behavior/state` reports `rules_source` (`file` or `live`) and
`rules_revision`. The revision is 0 at startup and increments with each
applied change. A replacement does not clear the action-fault latch, and it
does not bypass the referee, clock and match guards.

## Extend it

Editing rule boxes needs no restart (see above). Changing guards, adding
waypoints or composing new subtrees from registered nodes requires only
editing XML and restarting the simulation. C++ does not need rebuilding for those edits. The files use
BehaviorTree.CPP v3 XML. `sentry_match.xml` has the `SentryMatch`, `RuleAction`,
`HealthyMatch`, `Patrol` and `Retreat` subtrees; `sentry_rules.xml` has `Rules`.
To add an action, add an `ActionIs` branch to `RuleAction`; rules can then
choose it. Both files are distinct from Nav2's navigation XML.

| Node | Purpose | Main inputs |
|---|---|---|
| `InputsValid` | Detect missing/stale/duplicate referee or mission sources and stalled clock | `timeout_s`, `clock_timeout_s`; outputs `fault` |
| `MatchRunning` | Check match phase and allowed remaining time | `progress`, `minimum_remaining_s`, `maximum_remaining_s` |
| `EvaluateRules` | Tick the rules tree; fail if no box decides | none |
| `ActionIs` | Test the action that the rules chose | `action` |
| `RobotHealthy` | Check HP and heat (kept for custom trees) | `minimum_hp`, `maximum_heat` |
| `ActionHealthy` | Test whether an action failure is latched | none |
| `TeamIs` | Select home for the received team | `team` |
| `Mission` | Publish the selected symbolic mission | `state` |
| `Stop` | Cancel pending/active actions and report a stop reason | `mission` |
| `Navigate` | Asynchronous Nav2 `NavigateToPose` request | `goal`, `frame`, `x`, `y`, `yaw`, `mode`, `timeout_s` |
| `Spin` | Asynchronous Nav2 `Spin` request | `goal`, `yaw`, `timeout_s`, `once` |
| `Hold` | Stay in place until the branch changes | `detail` (telemetry text) |
| `Sweep` | Scan while its concurrent branch is active | `period_s`, `yaw_deg`, `pitch_deg` |
| `CompareStat` | Rules file only: compare one stat with a whole number | `subject`, `stat`, `op`, `value` |
| `Decide` | Rules file only: choose an action; `name` is the box name | `action` |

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

The rule boxes (2026-11-08) were tested outside the lab image: in a
`ros:humble-ros-base` container with BehaviorTree.CPP 3.8.7 and `nav2_msgs`
built from source, and the interface packages from the pinned Controls and CV
commits. The three suites passed. They now add the rules parity checks,
comparison boundaries, AND and first-match order, the hold action, 24 rejected
rules files, and a ROS test that reads the retained ammo topic and holds
position. Live replacement (2026-11-09) adds C++ checks: the same action
keeps the goal and patrol position, a changed action cancels before the new
goal starts, there are no-op and rejected documents and stale revisions, and
replacement during standby and a fault latch. ROS tests use the real
parameter service. They check that a delayed cancellation still blocks the
replacement goal, that a late acceptance after a reload is canceled, that
`allow_live_reload` is read-only, and that a disabled node refuses reloads. Run `bash scripts/build_xml_strategy.sh` in the lab image before you
report these as passing there. The rule boxes have not been run in Gazebo.

`arc_sim/behavior_rules.py` is the dashboard's Python validator. The documents in
`simulation/sentry_sim/test/rules_corpus.py` are checked against it on the host and
against a real `sentry_tree` in `test_strategy_ros.py`, so the two cannot drift
unnoticed. The editor is deliberately stricter on a few documents the loader
accepts (`EDITOR_STRICTER` in that file): a leaf node with children, which the loader
ignores and a box cannot show, and XML the loader's parser tolerates.

On 2026-11-05, on the same 0–400 scale as now (just before the 0–100 period), the
operator reported successful Gazebo patrol, HP-100 retreat, and HP-400 patrol resumption,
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
