# ArcSim dashboard

Run `./arc`; setup and AGX instructions are in [Quickstart](../QUICKSTART.md).
The local host server serves the page, proxies the ROS bridge and runs the existing
CLI lifecycle commands. The browser needs no ROS installation or third-party account,
and the page makes no request outside this machine.

## One page, three states

The page is organised by what you are doing. The top bar is the same in all three:
the scenario and the state in words, a readiness pill, the Operator / Developer
switch, and **Stop** at the far right, which never moves and is never covered.

**Setup** (nothing running): pick a world, pick who drives, press **Start**.

![Setup: scenario cards, who drives, and one Start button](images/dashboard-setup.png)

**Live** (a run is starting or running): the tactical map is the centre, with the
robot camera as an inset you can swap with it. Above it, our Sentry's health, ammo,
heat and the match timer. On the right, only the panels this run uses. Along the
bottom, **More**: logs, metrics, checks, recording, resets, Gazebo / RViz, keys, runs.
The page does not scroll at 1366 x 768 or larger; the right rail scrolls by itself
when a run has more panels than fit.

![Live, Match Autonomy on the Sentry Tournament field: Behavior rules and Match controls side by side](images/dashboard-live-match-autonomy.png)

**Review** (a run ended while the page was open): the last run's numbers, and in
Developer view the saved runs, metrics and logs, with **Start again** back to Setup.

![Review: the last run, saved runs with the aim-error timeline, and the run log](images/dashboard-review.png)

### The words

Internal values and API names are unchanged; the page gives each a plain label.

| Setting (API value) | On the page | What it means |
|---|---|---|
| scenario | **1. Where and what** | The world and the test. Cards for the three full battle worlds; **All scenarios** (Developer) lists every file. |
| control mode `manual` / `aim` | **I drive** | Keyboard or gamepad. You steer and fire. |
| control mode `nav` | **Click to go** | Click the map and Nav2 drives there. |
| control mode `full` | **The robot's strategy** (Match Autonomy) | The Sentry follows its behavior rules. You change its health and watch. |
| control mode `configured` | set by the test | An engineering test sets its own driving and faults. |
| autonomy profile `practice` | **Diagnostics: Light** | Faster. No robot camera or wheel diagnostics. |
| autonomy profile `validation` | **Diagnostics: Full** | Robot camera and every diagnostic. Uses more GPU. |
| Controls source `stable` | **Controls code: Pinned version** | The team's tested Controls commit. |
| Controls source `local` | **Controls code: My local checkout** | Builds and runs the Controls folder you choose. |
| view `headless` | **Windows: Dashboard only** | No Gazebo or RViz windows. Sensors still render on the GPU. |
| view `visual` | **Windows: Gazebo and RViz available** | Open them from More during the run. |

Diagnostics, Controls code and Windows are under **Advanced** in Setup (the last
two in Developer view). Diagnostics appears whenever Nav2 drives, which is when the
launcher uses it.

![Setup in Developer view with Advanced open: the Tournament duel, All scenarios, Diagnostics, Controls code and Windows](images/dashboard-setup-developer.png)

The readiness pill says what is ready and what to do about what is not: "Sim ready",
"Starting: waiting for sensors", "Start failed: sensors". Click it for the five
lights in words (Simulator, Sensors, Detection, Auto-aim, Terminal keyboard); it
opens by itself while a run starts. Readiness means the startup gates passed, not
continuous health; the data pill beside it covers that (see below).

## What shows when

A run does not use every panel. One table in the page (`#panel-table` in
`arc_sim/launcher.html`) says which panel belongs to which state, control mode and
view, and what the run must provide; one function (`applyLayout`) reads it. What a
run provides comes from the launcher (`provides` in `/api/status`: camera, referee,
opponent, Nav2, shooter, auto-aim), so the page holds no scenario names.

| Panel | State | Who drives | The run must have | View |
|---|---|---|---|---|
| Scenario cards, Who drives, Start | Setup | any | | both |
| All scenarios | Setup | any | | Developer |
| Advanced: Diagnostics | Setup | Click to go, strategy | | both |
| Advanced: Controls code, Windows | Setup | any | | Developer |
| Health, ammo, heat and timer | Live | any | a referee | both |
| Tactical map | Live | any | | both |
| Robot camera (map inset) | Live | any | a camera | both |
| Drive | Live | I drive, engineering tests | no Nav2 | both |
| Fire | Live | any | a shooter | both |
| Go to a point | Live | all but strategy | Nav2 | both |
| Behavior rules | Live | strategy | | both; editing is Developer |
| Match controls | Live | any | a referee | both |
| Opponent | Live | any | an opponent | both |
| Recording, Resets, Gazebo / RViz | Live | any | | both |
| Run checks | Live | any | | Developer |
| Keys, Last run | every state | any | | both |
| Saved runs, Live metrics, Logs and debug | every state | any | | Developer |

![Live, an engineering test in Developer view with Logs open from the More bar](images/dashboard-live-engineering-test.png)

A panel the run does not use leaves the layout but stays reachable. **Not used in
this run**, at the bottom of the right rail, names each one with the reason
("Robot camera: the camera is off in Light diagnostics") and a **Show** button, and
**Show all panels** brings them all back. Developer panels are listed there in
Operator view with a **Switch to Developer** button. The layout is decided when the
run starts, or when you change the control mode, the view or a Show choice. A poll
never rearranges it.

## Operator workflow

- **Scenario:** Operator view offers Battle Practice and Autonomy Practice. Developer
  view adds the Sentry Tournament duel and, under All scenarios, the other practice
  worlds and the engineering tests. Scenarios configure the world and stack;
  engineering checks measure whether a specific integration works.
- **Diagnostics (autonomy runtime):** Light omits the robot camera and wheel
  diagnostics and bounds clock delivery. Full includes the camera and full
  diagnostics. Match Autonomy retains its mission/behavior nodes in both profiles and
  routes HP test inputs through the ROS referee source. Both Match Autonomy profiles
  bound clock delivery to 100 Hz by default; the simulated referee uses a wall-time
  heartbeat so slow physics does not make valid test state expire. See the
  [lab audit](LAB_PERFORMANCE_AUDIT.md).
- **The robot's strategy (Match Autonomy):** the [XML strategy](XML_STRATEGY.md) owns
  navigation goals. Match controls inject simulated referee state; low HP/overheat
  selects retreat. The map's footer shows the mission, the XML filename and the
  running branches. Manual map goals are available in Click to go rather than
  alongside the autonomous tree.
  HP is real competition HP, 0–400 (the Sentry's 400 in ARCC Season 2): 400 is
  full health, below 252 requests retreat with the default rules, and 252 or more
  permits patrol when the other match conditions pass. The HP field, its label
  and its error message all say 0–400. (This screenshot and the two under
  "Editing the rule boxes" are of the classic layout.)

  ![The Match panel: the HP column and the HP field both say 0–400](images/hp-scale-match-panel.png)
- **Controls code:** Pinned version enforces clean pinned dependencies. My local
  checkout accepts an existing Controls checkout and builds it separately. See
  [Local Development](../QUICKSTART.md#test-an-existing-controls-checkout).
- **Start / Stop:** one world and clock. Closing the page releases browser driving
  but does not stop the simulation. Stop or launcher Ctrl+C shuts it down. Space
  never presses a focused Start or Stop (it is the drive stop key); Enter does.
- **Views:** tactical map, robot camera, Open Gazebo and Open RViz (More, Gazebo /
  RViz). Dashboard only disables GUI windows; it still renders sensors on the GPU.
- **Drive:** "Drive with this keyboard" uses W/S forward/back, A/D sideways, Q/E
  turn, Space stop, Esc release. "Drive from the ./arc terminal" is a separate
  selection. "Use gamepad" uses RT deadman, left stick translation, right X turn and
  A fire. Input ownership and timeout prevent competing manual command streams.
  Typing in any field, list or the rule editor never drives or fires, and leaving the
  page or switching tabs releases driving.

  ![Live, an operator driving Battle Practice](images/dashboard-live-drive.png)
- **Click to go:** manual driving is disabled when Nav2 owns the chassis. Enter X/Y
  and press Go, or tick **Click map to navigate** and click a clear point. Goals face
  +X. The goal marker appears the moment you click and says what became of the goal:
  *Sending*, *Goal sent*, *Nav2 driving* (accepted), *Arrived*, *Canceled*, *Failed*,
  or *Stopped short* when Nav2 reports the goal done but the robot is more than 0.5 m
  from it (seen with goals sent about a second apart). The line under the Go button
  says the same in words, with the distance to go. The structural tactical map is not
  the observed occupancy grid; use RViz `/map` to inspect observed free space.
  Production planning refuses unknown space.

  ![Live, Click to go: the goal marker and its status](images/dashboard-live-click-to-go.png)
- **Fire once / F:** optional physical shooting when the plugin is enabled. Impacts
  identify armor versus body/wall; no referee ammunition or heat authorization.
- **Resets / recordings / bookmarks:** under More; see [Scenarios](SCENARIOS.md).
  Match controls affect the placeholder game state; Match Pause does not pause
  Gazebo physics.
- **Behavior rules:** in a Match Autonomy run, the boxes the robot is running, with
  the box that is firing outlined and tagged "Running now". Operator view is
  read-only; see below for editing.

## Old data is never shown as live

The data pill in the top bar reads "Data live · 0.1 s ago" while the bridge answers.
When something stops answering, the page says which thing, how old the data is, and
whether Stop can still reach the simulation; the HUD, the map and the camera are
dimmed and the map is stamped "OLD DATA · N s".

| What stopped | The page says | Stop |
|---|---|---|
| The dashboard bridge (in the container) | "The dashboard bridge is not answering (N s). Positions, health and the timer are old." | still works |
| The simulation clock | "The simulation clock has not moved for N s." | still works |
| The launcher (`./arc`) | "ArcSim is not answering (N s)… press Ctrl+C in the ./arc terminal." | cannot reach it |

![The bridge was killed mid-run: the data is marked old and Stop still works](images/dashboard-stale-data.png)

Polls that get no answer give up after a few seconds, so the age keeps counting. A
poll also never rebuilds something you are using: open lists stay open, a field keeps
its focus and half-typed value, and a rule draft is not replaced.

## Data and control path

```text
Gazebo / ROS → simulation/arc_dashboard/dashboard_bridge.py (127.0.0.1:8767)
            → arc_sim/launcher.py → browser
browser input → launcher control proxy → ROS bridge → existing production interfaces
```

`dashboard_state.py` produces JSON from odometry, TF, opponent plate poses, aim,
CV estimates, shooting events and autonomy status. The camera is JPEG from
`/camera/image`. The host scene endpoint reads the selected world's geometry.
Solid footprints/trails show simulator pose; dashed/hollow marks show CV estimates.
The autonomy pose is ideal Odin-output emulation, not an independent estimator.
On the map red is `#ff8f6b` and blue is `#6fb2ff`, and each robot is also labelled
with its team in text.

The bridge is **not read-only**: bounded manual commands, fire and navigation goals
use its control endpoints. Navigation follows `/goal_pose` → production
`foxglove_nav_goal.py` → Nav2 `NavigateToPose`; no second planner lives in the UI.
The bridge numbers each goal it publishes and reports Nav2's word on it
(`autonomy.goal` in `/state`, from `/navigate_to_pose/_action/status`).

### Speed, measured

Measured on this PC (WSL2, RTX GPU) with headless Chromium, before and after the
redesign. "Heavy" is Battle Practice, Click to go, Full diagnostics (camera on);
"light" is Autonomy Practice, Click to go, Light diagnostics.

| | Before | After |
|---|---|---|
| Map click to the goal marker on screen, heavy (median of 6; range) | 24.5 ms (11.6–88.7) | 2.3 ms (1.7–4.3) |
| Map click to the goal marker on screen, light (median of 6; range) | 20.6 ms (7.0–30.0) | 1.4 ms (1.2–15.2) |
| Pose update interval, heavy (median; p95) | 200 ms; 224 ms | 105 ms; 160 ms |
| Pose update interval, light (median; p95) | 200 ms; 205 ms | 100 ms; 108 ms |
| Bridge CPU, heavy (100 % = one core) | 60–67 % | 63–64 % |
| Bridge CPU, light | 14.4–15.0 % | 14.4–15.1 % |
| Launcher CPU, heavy | 15–17 % | 17.6 % |
| Launcher CPU, light | 6.5 % | 7.0 % |

The marker used to wait for the goal request to return; it is now drawn in the
click's own handler and is on screen by the next frame (the two 12–15 ms samples in
the light run are a full frame's wait). The redesigned layout polls the live state every 100 ms instead
of 200 ms (the classic layout keeps 200 ms). The bridge's CPU did not move outside
run-to-run noise at either rate, because it is dominated by the camera, not by
`/state`; the launcher costs about half a point more of one core. What the page
cannot shorten is Nav2 itself: about 0.3 s to accept a goal, then planning and a
0.20 m/s drive. `scripts/battle_tools.py` emulates the page's polling and uses the
new rate.

## Editing the rule boxes

In Developer view the Behavior rules panel edits a draft. Boxes are checked top to
bottom and the first whose conditions all hold decides; drag a box by its grip to
reorder it (or focus the grip and press the up and down arrows). Nothing reaches the
robot until **Apply to robot**, and the panel marks a draft as unapplied until then.
From a fresh page in Developer view the whole loop is five clicks without
scrolling: The robot's strategy, Start, Set match running, a rule's value, Apply to
robot.

- A red outline and reason mean Apply is blocked. The launcher validates through
  `arc_sim/behavior_rules.py`, which accepts what the C++ loader accepts; duplicate box
  names are also blocked, because the firing box is found by name.
- Amber warnings are a box that can never fire: an earlier box always catches it,
  or its own conditions contradict each other. A neutral note lists value ranges that
  fall through to **Otherwise**, which is often intended.
- Options marked "not wired yet" have no source in the simulation.
- Health is real HP: the stat reads "health (0–400)", the number field shows the
  range, and a value above 400 is refused with it.

  ![A health box set to 350, inside the 0–400 range](images/hp-scale-behavior-panel.png)

  ![A health box set to 401, refused with "hp value must be from 0 to 400"](images/hp-scale-behavior-panel-refuses-401.png)
- **Apply to robot** sends the rules with the revision the draft was based on. If
  someone else applied first the panel says "Rules changed, reload" and keeps your
  draft until you press Reload. The current goal restarts only if the chosen action
  changes.
- **History** lists each version applied in this run, saved under `runs/<id>/rules/`
  along with the rules the run started with, and can revert to any of them.
- **More** holds **Export** and **Import**, which move a rules file in and out of the
  draft, and **Save as default**, which writes
  `simulation/sentry_sim/behavior_trees/sentry_rules.xml` in this checkout for later
  runs. Save as default is separate from Apply and does not change the running robot.

The highlight follows `/behavior/state` at the dashboard's 1.5 s poll. The rule grammar
is in [XML strategy](XML_STRATEGY.md#rule-boxes).

![Live at 1366 x 768: a rule edit applied on a running match](images/dashboard-live-match-autonomy-1366.png)

## Classic layout

The layout before the redesign is still there: open the page with `?classic=1`, or
press **Classic** at the right of the More bar. The choice is remembered; `?classic=0`
or the **New layout** link at the top of the classic page returns.

![The classic layout, ?classic=1](images/dashboard-classic.png)

It is the same page, not a copy. The classic markup stays in the file in its old
order, and the redesigned layout moves those same elements into its own frame at
load. The classic layout keeps its own wording, colours and 200 ms map refresh, and
shares the fixes that are not layout: the goal status, the poll and typing safety.

## Where everything went

Every control of the page before the redesign, where it is now, and when it shows.
"Rail" is the right-hand column in Live; "More" is the bar under the map (and at the
foot of Setup and Review). Anything marked "when the run has…" is otherwise listed
under **Not used in this run** with a **Show** button.

| Old card | Control (`id`) | Where it is now | Shows when |
|---|---|---|---|
| Header | Operator / Developer (`mode-operator`, `mode-developer`) | Top bar | always |
| Banners | Error box (`error`) | Message strip: over the top of the map in Live, top of the page otherwise | when there is an error |
| Banners | Fault banner (`fault-banner`) | Message strip | while a fault scenario runs |
| Tactical map | Map and its note (`map`, `map-note`), Map key | Centre of Live; the note and key at the map's bottom left | Live |
| Robot POV | Camera image, message, age (`pov`, `pov-msg`, `pov-note`) | Robot camera inset on the map, with **Swap with map** | Live, when the run has a camera |
| Practice controls | Browser WASD, Terminal keyboard, Gamepad, input status (`use-browser-keyboard`, `use-keyboard`, `use-gamepad`, `practice-input`) | Rail: **Drive** ("Drive with this keyboard", "Drive from the ./arc terminal", "Use gamepad") | Live, I drive or an engineering test, when Nav2 does not drive |
| Practice controls | Fire (F), impacts (`practice-fire`, `practice-impact`) | Rail: **Fire** ("Fire once (F)"); the F key as before | Live, when the run has a shooter |
| Practice controls | Opponent motion (`opponent-motion`) | Rail: **Opponent** | Live, when the run has an opponent |
| Practice controls | Goal X/Y, Go, Click map to navigate, feedback, map status (`autonomy-controls`, `nav-x`, `nav-y`, `nav-goal`, `nav-click`, `nav-feedback`, `nav-status`) | Rail: **Go to a point** | Live, when Nav2 drives and the strategy does not own it |
| Match | Source, state, Start/Set Running, Pause, End, Reset/Set Idle (`match-source`, `match-state`, `match-start`, `match-pause`, `match-end`, `match-reset`) | Rail: **Match controls** | Live, when the run has a referee |
| Match | Set manually: robot, field, value, button (`set-robot`, `set-field`, `set-value`, `set-apply`) | Rail: **Match controls**, second row ("Set"); the robot list hides when there is one robot | Live, when the run has a referee |
| Match | Timer, its note, the robots table, the note (`match-timer`, `match-timer-note`, `match-robots`, `match-note`) | Rail: **Match controls**, **All values**; the timer and our Sentry's values are also the HUD | Live, when the run has a referee |
| Match | Behavior line, XML line (`behavior-state`, `behavior-tree`) | Bottom left of the map | Live |
| Scenario | Card title (`simulation-title`) | The top bar's title | classic layout only |
| Scenario | Scenario (`scenario`), description (`desc`) | Setup: **1. Where and what** cards; the list itself and its description in **All scenarios** | Setup (All scenarios: Developer) |
| Scenario | Robot control (`control-mode`) | Setup: **2. Who drives** cards | Setup |
| Scenario | Autonomy runtime (`autonomy-profile`) | Setup, Advanced: **Diagnostics** | Setup, Click to go or The robot's strategy |
| Scenario | Controls source, checkout path, speed limit, Verify, running source (`controls-mode`, `controls-local`, `controls-path`, `controls-demo`, `controls-verify`, `controls-source-note`) | Setup, Advanced: **Controls code** | Setup, Developer |
| Scenario | Visual / Headless | Setup, Advanced: **Windows** | Setup, Developer |
| Scenario | Start Simulation (`start`) | Setup, bottom right ("Start") | Setup |
| Scenario | Stop Simulation (`stop`) | Top bar, far right ("Stop") | always; enabled while a run is active |
| Scenario | Run Checks (`check`) | More: **Run checks**, with the result | Live, Developer |
| Active simulation | Name, detail, lights, controller hint, modes (`active`, `active-detail`, `lights`, `controller-hint`, `modes-line`) | **Readiness**: click the pill in the top bar; the name is also the top bar's title | always (hint and modes: Developer) |
| Active simulation | Recording mark (`rec-state`) | Top bar | while recording |
| Reset & record | Reset Target, Robot Poses, Scenario, Match, Metrics (`reset-target`, `reset-robots`, `reset-scenario`, `reset-match`, `reset-metrics`) | More: **Resets** | Live (Reset Metrics: Developer) |
| Reset & record | Start Recording, bookmark note, Bookmark (`record`, `mark-text`, `mark`) | More: **Recording** | Live |
| Reset & record | Result of the last action (`practice-note`) | Message strip | after an action |
| Views | Open Gazebo, Open RViz, why not (`view-gazebo`, `view-rviz`, `views-detail`) | More: **Gazebo / RViz** | Live |
| Last run | Name, tiles, note (`last-run-name`, `last-run`, `last-run-note`) | Setup and Review, on the page; More: **Runs** in Live | always |
| Live metrics | Age, tiles, note (`metrics-age`, `metrics`, `metrics-note`) | More: **Live metrics**; on the page in Review | Developer |
| Terminal key reference | Keys (`keys`) | More: **Keys** | always |
| Behavior rules | Panel, source, status, boxes, Otherwise, problems, warnings, notes (`rules-card`, `rules-source`, `rules-status`, `rules-boxes`, `rules-otherwise`, `rules-general`, `rules-warnings`, `rules-notes`) | Rail: **Behavior rules** | Live, The robot's strategy |
| Behavior rules | Add box, Apply, Discard, unapplied mark, conflict and Reload, notice (`rules-add`, `rules-apply`, `rules-discard`, `rules-dirty`, `rules-conflict`, `rules-conflict-text`, `rules-reload`, `rules-notice`) | Rail: **Behavior rules**, the row under the boxes ("Add rule", "Apply to robot", "Discard") | Live, The robot's strategy, Developer |
| Behavior rules | History and Revert (`rules-history-box`, `rules-history`) | Rail: **Behavior rules**, **History** | Live, The robot's strategy, Developer |
| Behavior rules | Export XML, Import XML, file picker, Save as default (`rules-export`, `rules-import`, `rules-file`, `rules-save-default`) | Rail: **Behavior rules**, XML drop box at top; Export and Save as default in **More** | Live, The robot's strategy, Developer |
| Saved runs | Run list, Replay Last Run, Play, Open Run Folder, timeline, its note, detail, log (`runs`, `replay`, `play`, `open-folder`, `timeline`, `timeline-note`, `run-detail`, `run-log`) | More: **Runs**; on the page in Review | Developer |
| Debug | Debug table (`debug`) | More: **Logs**, under Debug | Developer |
| Log | Log (`log`) | More: **Logs**; on the page in Review | Developer |

No endpoint was removed or changed meaning. `/api/status` gained `provides`, the
bridge's `/state` gained `autonomy.goal` and its `/goal` answer gained `seq`, and
the launcher serves `/assets/logo.svg` or `/assets/logo.png` when that file exists.

## Changing the page

- **A new control inside an existing card** comes along with the card; nothing to do.
- **A new card or a control outside the existing ones:** add a slot for it in the
  shell (`<span data-take="its-id">` inside `#v2`), and if it is a panel of its own,
  a row in `#panel-table`. `tests/unit/test_dashboard_layout.py` fails until every id
  in the classic markup has a place, and holds the expected panels for every
  scenario, control mode, profile and view.
- **New styles** for the redesigned layout go in the second `<style>` block and start
  with `body.layout-v2` (or use an id or class that exists only in the shell); the
  same test checks that none can reach the classic layout.
- **The team logo:** drop `logo.svg` (or `logo.png`) into `arc_sim/assets/`. Until
  then the top bar reads "NYU ARC Robotics · ArcSim".
- The page works offline and is sent with a Content-Security-Policy that allows only
  itself and its own API. No fonts, scripts or images come from anywhere else.

## Developer mode and limits

Developer view adds logs, checks, metrics, saved-run inspection, rule editing, the
Sentry Tournament duel and the engineering tests. The launcher's `/api/parity`
exists but no page shows it. Aim-error charts replay recorded metrics, not world
physics or a ROS bag. Saved evidence lives under `runs/`; see
[Current status](../CURRENT_STATUS.md) for acceptance.

HP, ammo, heat and the timer are manual placeholders in `match.json`, shared with
`./arc match`; official rule values remain unset in `rules/arc2026.yaml`. That is why
only Health has a meter in the HUD: ammo, heat and the timer have no maximum to
measure against.

There is no browser 3D engine, streamed point-cloud viewer or browser physics
replay. Use the existing Gazebo/RViz windows. Those future designs are intentionally
not presented as installed components.

The Behavior rules panel has a small XML drop box at the top in Developer mode.
Drop one `.xml` file (up to 64 KB), or select **Choose XML**, to replace the draft
rule boxes using the existing XML validator. Select **Apply to robot** to activate
the imported rules. Invalid files leave the current draft and live rules intact.
