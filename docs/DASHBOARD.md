# ArcSim dashboard

Run `./arc`; setup and AGX instructions are in [Quickstart](../QUICKSTART.md).
The local host server serves the page, proxies the ROS bridge and runs the existing
CLI lifecycle commands. The browser needs no ROS installation or third-party account.

## Operator workflow

- **Scenario:** Operator mode offers Battle Practice and Autonomy Practice. Developer mode also
  exposes engineering tests. Scenarios configure the world and stack; engineering
  checks measure whether a specific integration works.
- **Autonomy runtime:** Practice omits POV and wheel diagnostics and bounds clock
  delivery. Validation includes the camera and full diagnostics. Match Autonomy
  retains its mission/behavior nodes in both profiles and routes HP test inputs
  through the ROS referee source. Both Match Autonomy profiles now bound clock
  delivery to 100 Hz by default; the simulated referee uses a wall-time heartbeat
  so slow physics does not make valid test state expire. See the
  [lab audit](LAB_PERFORMANCE_AUDIT.md).
- **Match Autonomy:** the [XML strategy](XML_STRATEGY.md) owns navigation goals.
  Match controls inject simulated referee state; low HP/overheat selects retreat.
  Behavior shows the XML filename and running branches. Manual map goals are
  available in Navigation mode rather than alongside the autonomous tree.
  HP is real competition HP, 0–400 (the Sentry's 400 in ARCC Season 2): 400 is
  full health, below 252 requests retreat with the default rules, and 252 or more
  permits patrol when the other match conditions pass. The HP field, its label
  and its error message all say 0–400.

  ![The Match panel: the HP column and the HP field both say 0–400](images/hp-scale-match-panel.png)
- **Controls source:** Stable enforces clean pinned dependencies. Local Development
  accepts an existing Controls checkout and builds it separately. See
  [Local Development](../QUICKSTART.md#test-an-existing-controls-checkout).
- **Start / Stop:** one world and clock. Closing the page releases browser driving
  but does not stop the simulation. Stop or launcher Ctrl+C shuts it down.
- **Views:** tactical map, robot POV, Open Gazebo and Open RViz. Headless/Testing
  disables GUI windows; it still renders sensors on the GPU.
- **Practice driving:** Browser WASD uses W/S forward/back, A/D sideways, Q/E turn,
  Space stop, Esc release. Terminal keyboard is a separate selection. Browser
  gamepad uses RT deadman, left stick translation, right X turn and A fire.
  Input ownership and timeout prevent competing manual command streams.
- **Autonomy:** manual driving is disabled when Nav2 owns the chassis. Enter X/Y
  and Send Nav2 goal, or enable **Click map to navigate** and click a clear point.
  Goals face +X. A crosshair marks the request, not Nav2 acceptance or arrival.
  The structural tactical map is not the observed occupancy grid; use RViz `/map`
  to inspect observed free space. Production planning refuses unknown space.
- **Fire once / F:** optional physical shooting when the plugin is enabled. Impacts
  identify armor versus body/wall; no referee ammunition or heat authorization.
- **Resets / recordings / bookmarks:** see [Scenarios](SCENARIOS.md). Match controls
  affect the placeholder game state; Match Pause does not pause Gazebo physics.
- **Behavior rules:** in a Match Autonomy run, the boxes the robot is running, with
  the box that is firing highlighted. Operator mode is read-only; see below for editing.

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

The bridge is **not read-only**: bounded manual commands, fire and navigation goals
use its control endpoints. Navigation follows `/goal_pose` → production
`foxglove_nav_goal.py` → Nav2 `NavigateToPose`; no second planner lives in the UI.

## Editing the rule boxes

In Developer mode the Behavior rules panel edits a draft. Boxes are checked top to
bottom and the first whose conditions all hold decides; drag a box by its grip to
reorder it (or focus the grip and press the up and down arrows). Nothing reaches the
robot until **Apply**, and the panel marks a draft as unapplied until then.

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
- **Apply** sends the rules with the revision the draft was based on. If someone else
  applied first the panel says "Rules changed, reload" and keeps your draft until you
  press Reload. The current goal restarts only if the chosen action changes.
- **History** lists each version applied in this run, saved under `runs/<id>/rules/`
  along with the rules the run started with, and can revert to any of them.
- **Export XML** and **Import XML** move a rules file in and out of the draft.
- **Save as default** writes `simulation/sentry_sim/behavior_trees/sentry_rules.xml` in
  this checkout for later runs. It is separate from Apply and does not change the
  running robot.

The highlight follows `/behavior/state` at the dashboard's 1.5 s poll. The rule grammar
is in [XML strategy](XML_STRATEGY.md#rule-boxes).

## Developer mode and limits

Developer mode adds logs, checks, metrics, parity details and saved-run inspection.
Readiness lights mean startup gates passed, not continuous health. Aim-error
charts replay recorded metrics, not world physics or a ROS bag. Saved evidence
lives under `runs/`; see [Current status](../CURRENT_STATUS.md) for acceptance.

HP, ammo, heat and the timer are manual placeholders in `match.json`, shared with
`./arc match`; official rule values remain unset in `rules/arc2026.yaml`.

There is no browser 3D engine, streamed point-cloud viewer or browser physics
replay. Use the existing Gazebo/RViz windows. Those future designs are intentionally
not presented as installed components.
