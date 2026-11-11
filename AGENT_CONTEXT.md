# ArcSim agent context

Updated 2026-11-05. Read this file, `README.md`, and `CURRENT_STATUS.md` before
continuing work. This is a handoff for the current lab-PC performance and XML
autonomy changes, not a blanket acceptance report.

## Scope and user preferences

- This repository operates **simulated robots only**. Do not connect to a
  physical robot or describe simulation interfaces as physical hardware tests.
- Explain findings and material architecture changes before editing. The user
  previously requested an audit first; later explicitly authorized the GPU,
  timing, XML migration, HP-scale changes, and committing/pushing this work.
- Work on `sentry-behavior-integration`; the remote is the existing GitLab
  `origin`. Do not force-push or change the remote to work around authentication.
- Production checkouts under `deps/` are separate repositories with their own
  `AGENTS.md`. They were not modified in this work. Keep production Controls/CV
  implementations in their owning repositories.
- Do not treat everything as XML: match strategy is XML; ROS configuration,
  models, launch composition, and action implementations retain suitable formats.

## Runtime and performance

Despite the directory name `isaac-sim`, this is ROS 2 Humble + Gazebo Harmonic
in Docker, not NVIDIA Isaac Sim. The host runs `./arc` and the browser dashboard.

The lab host has an i9-11900K (8 cores/16 threads), RTX 4090, and about 30 GiB RAM.
The severe camera slowdown was confirmed to be CPU software rendering:
`GL_RENDERER = llvmpipe`, no NVIDIA/DRI devices in the container, and no GPU
overlay. The operator subsequently installed/configured NVIDIA Container
Toolkit using `bash scripts/setup_lab_gpu.sh`. A later capture confirmed
`GL_RENDERER = NVIDIA GeForce RTX 4090/PCIe/SSE2` and `gpu-runtime.yaml`.

Full-camera standby comparison, combined GPU/timing changes:

| Metric | Before | After |
|---|---:|---:|
| Real-time factor | 0.1382 | 0.9962 |
| Container CPU, 100% = one logical CPU | 455.68% | 360.02% |
| Gazebo CPU, including rendering | 284.19% | 95.55% |
| Host GPU utilization, single snapshot | 8% | 42% |

The simulation ran about 7.2 times faster while container CPU fell 21%.
CPU excludes host Docker Compose; GPU snapshots include desktop work and
are not interval averages. Do not present this as a moving-match benchmark
or isolate GPU savings from the clock changes without another experiment.

Ignored evidence directories on this PC:

- `runs/lab-diagnostic-yVX8hkmt`: full-camera software-rendering baseline.
- `runs/lab-diagnostic-jJA99V7i`: full-camera NVIDIA rendering after setup.

These artifacts are local and are not included in the repository push. The
measurement method and numbers are in `docs/LAB_PERFORMANCE_AUDIT.md`.
`docs/PERFORMANCE.md` is a different historical WSL2 host audit; do not mix
its machine, workload, or measurements with this native Linux baseline.

Match Autonomy defaults to bounded 100 Hz ROS clock delivery in both runtime
profiles. Explicit `ARC_ROS_CLOCK_HZ=0` restores every-tick delivery. Physics
remains 1 ms, camera 640×480 at 30 Hz, LiDAR 10 Hz (15 Hz before the Odin1
firmware sensor model). The referee test source
publishes 5 Hz wall-time heartbeats because consumers expire received state
using steady wall time. A sim-time heartbeat caused the old stale-state cycle
at low RTF. Do not mask timing faults by casually increasing safety timeouts.

## XML strategy implementation

Canonical strategy: `simulation/sentry_sim/behavior_trees/sentry_match.xml`
(guards, actions, poses) and `sentry_rules.xml` (rule boxes that choose the
action). Rule-editor work (branch `behavior-rule-editor`, 2026-11-08) is in
steps: 1) rule boxes and parity tests, 2) live reload of `sentry_rules.xml`
in `sentry_tree`, 3) a dashboard Behavior panel. Steps 1 and 2 are done; see
`docs/XML_STRATEGY.md` "Rule boxes". Draft MR: isaac-sim !4.

- `simulation/sentry_sim/include/sentry_sim/strategy.hpp`: ROS-independent
  BehaviorTree.CPP v3 nodes, context, conditions and action interfaces.
- `simulation/sentry_sim/src/sentry_tree.cpp`: ROS executable `sentry_tree`,
  node name `sentry_behavior`; action transport and dashboard telemetry.
- `simulation/sentry_sim/sentry_sim/strategy_config.py`: overlays named
  deployment goals into generated XML without copying strategic policy.
- `simulation/sentry_sim/sentry_sim/autonomy.py`: launch composition.
- `docs/XML_STRATEGY.md`: authoring, lifecycle, ownership and limitations.

The old `scripts/sentry_behavior.py`, its YAML strategy, and its legacy tests
were replaced. In Match Autonomy (`control_mode=full`), the XML executor
replaces both the Python mission policy and the Python dispatcher. It publishes
the existing retained `/mission/state` and `/behavior/state` topics. JSON
telemetry adds `engine`, `tree`, `active_nodes`, `rule`, `action`, `rules` and
`ammo`. Navigation validation
still runs the pinned production mission manager as a passive policy node.

Tree priorities are fresh/unambiguous referee and clock state, running match,
healthy action executor, then the action that the rule boxes choose: patrol,
team-home retreat or hold position. Patrol
includes once-per-waypoint spins and concurrent scanning. Nav2 keeps its own
navigation behavior tree and owns planning/control/safety. Combined auto-aim
keeps gimbal ownership; the XML executor does not publish aim commands there.

Important implementation constraints:

- XML uses standard BT.CPP v3 `WhileDoElse` guards. Tests exposed a preemption
  issue with the initially considered ReactiveFallback implementation; preserve
  the verified halt-old-branch-before-entering-new-branch behavior.
- Navigate and Spin share one action lane. Cancellation must reach a terminal
  result before a replacement is sent. Late goal acceptance must be canceled.
  Cancellation timeout must never free the lane while an old goal may run.
- Action failures latch until match standby/start. Existing stale/duplicate
  source guards remain fail-closed.
- The operator-goal relay is omitted in Match Autonomy. The bridge rejects
  manual navigation goals and the dashboard hides those controls in that mode.
- New XML arrangements/parameters need a simulation restart, not recompilation.
  Exception: the rules tree can be replaced live through the `rules_xml`
  parameter when `allow_live_reload` is true (Match Autonomy). A replacement
  never restarts the match tree; only a changed action replaces the goal.
  New C++ primitives or executor changes need a workspace rebuild.
- `behavior_tree:=/arc/path/to/custom.xml` is supported by direct ROS launch,
  including the combined launch.
- Rules are a separate, synchronous tree that only chooses an action. Keep
  `SubTree`, motion and `Stop` out of it: BT.CPP v3 has no recursion check, and
  `load_rules` rejects those elements before it instantiates the tree.
- Rule stats are only those with a changing simulation source: HP, heat and
  the dashboard's manual ammo. Points, being hit, stage time left (a constant
  180 from the fake referee) and non-self subjects stay rejected until a real
  source exists. Hysteresis (minimum hold time per box) is a known gap.

## Current HP scale and speed

Simulation HP is **real competition HP**, whole numbers **0–400**, starting at
**400** (ARCC Season 2: the Sentry has 400 HP in the Sentry Tournament and 3v3).
The scale is written once per language: `SENTRY_MAX_HP` in
`simulation/sentry_sim/sentry_sim/health.py` and `kSentryMaxHp` in
`include/sentry_sim/strategy.hpp`; `tests/unit/test_hp_scale.py` holds them
together. The referee's `current_hp` is used as received, never rescaled.
The default rule `CompareStat hp lt 252` (in `sentry_rules.xml`) is 63 % of full
health: HP 0–251 retreats, HP 252–400 permits patrol if other conditions pass.
Dashboard and server reject HP outside 0–400, and the rules loader rejects HP
thresholds above 400. Heat remains capped by the default rule threshold 350; ammo/heat input units are unchanged.
`rules/arc2026.yaml` still holds no official values.

Navigation validation receives `minimum_hp=252` as a simulation parameter
override. Verification scripts use HP 100 (a quarter) for retreat and 400 for
healthy state. From 2026-11-05 (7eb9f0f) to 2026-11-11 the simulation used a normalized
0–100 scale (full health 100, retreat below 63): logs and rules files from
that period mean HP on that scale. A rules file whose header says `hp (0-100)`
loads with a warning; multiply its hp values by 4 to keep their meaning.

Autonomous translation is still limited to **0.20 m/s** by Nav2 and the
simulated MCU adapter. The chassis model supports 3.0 m/s, but no coordinated
higher-speed navigation profile has been implemented or accepted.

## Build, test and operate

Run from the repository root:

```sh
# With the simulation stopped: installs the executor and runs focused tests.
bash scripts/build_xml_strategy.sh

# Start the operator dashboard; choose Match Autonomy.
./arc

# In a SECOND terminal while a simulation runs:
sudo -v
bash scripts/diagnose_lab.sh

# Host regression suite; uses stand-ins, not the live simulator.
python3 -m unittest discover -s tests/unit -t .
git diff --check
```

The launcher owns its terminal while running: shell commands typed into it
are interpreted by the simulation controller. Use a second terminal for
diagnostics. Sudo credentials are terminal-specific. `sudo -v` in the user's
VS Code terminal does not grant the agent's shell sudo access. Do not request
passwords/tokens in chat or weaken Docker socket/group permissions.

The three focused container test suites passed after the XML migration:
`test_strategy` (12 policy/action scenarios), `test_strategy_config` (deployment
overlays), and `test_strategy_ros` (real ROS action servers in an isolated DDS
domain, no Gazebo movement). Final pre-commit validation passed all 272 host
tests and 15 focused component/config tests, plus Python compilation, shell
syntax and whitespace checks. HP normalization subsequently passed the
updated pure XML scenarios, component/config checks and HP/dashboard tests.
Do not claim the post-normalization ROS/Gazebo interaction was independently
retested unless new evidence exists.

Test-harness details worth preserving:

- Use ament `ENV SENTRY_TREE_BIN=...`, not `APPEND_ENV`, for the executable path.
  APPEND_ENV produced a leading colon and failed to execute the test node.
- Both the fake referee process and child executor must use the same
  `ROS_LOCALHOST_ONLY=1` discovery scope and isolated domain; restricting only
  the child caused `WAITING_FOR_STATE` in the container tests.

## Verified and still outstanding

The operator reported successful Gazebo XML patrol, retreat, and resumption,
and supplied the dashboard branch path showing `APPROACH_OBJECTIVE`,
`patrol_0_spin` accepted by Nav2, and concurrent scanning. Record this as
operator-reported interactive verification, not an agent-measured trajectory.

Still outstanding:

- Live match-end stop, overheat retreat, and acceptance after HP normalization.
- Quantitative motion/goal-clearance tests under moving-match load.
- Investigate high host Compose CPU and obstacle-filter queued-cloud replacement
  if they remain significant; neither was fixed by speculation in this change.
- Complete competition strategy: enemy selection/memory, resupply, official
  damage/ammo/heat/death rules and automatic firing authorization. The optional
  shooter remains manually triggered. XML migration does not implement these.
- No physical robot qualification, real image detector integration, or physical
  Odin localization acceptance is implied.
