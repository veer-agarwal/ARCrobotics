# Scenarios, resets and recordings

## Scenarios

Every scenario is one YAML file in `scenarios/`, validated by
`scenarios/schema.json`. The dashboard's list and the CLI both read these
files; there is no other copy. A scenario says **what happens**: robots,
spawns, the opponent's motion, sensors, the stack. It never says how the run
is watched. That is chosen when a run starts:

- **Visual / Interactive** is the default (`./arc up`, the dashboard): Gazebo
  renders headless, and Gazebo or RViz open whenever you ask.
- **Headless / Testing** (`./arc up --headless`, the dashboard): no window can
  open. `./arc check --live` and the benchmark always run this way.

A file with the old `display` or `operator` keys is refused with this
explanation. `title` is what the dashboard shows, `category` (`practice` or
`test`) groups the list, `description` says what it is for, and the `run`
block says how a run behaves:

| Field | Meaning |
|---|---|
| `run.duration_s` | stop after this many simulation seconds; `0` runs until you stop it (Sentry + opponent scenarios only) |
| `run.target_visibility` | what the Sentry's camera should see of the opponent: `always`, `intermittent` (hides and reappears) or `never` (occluded). Readiness gates and live checks follow it; see "Checks per scenario" |
| `robots[].sensors.operator_camera` | the Robot POV in the dashboard. Off unless needed: Gazebo renders it on the GPU. On in `sentry_vs_opponent`, `sentry_tournament_duel`, `jetson_autonomy`, `hardware_parity_smoke` and `camera_latency` |
| `robots[].perception` | errors injected into the **ideal** detector only: `dropout`, `latency_s`, `position_noise_m`, `angle_noise_deg`. Production code is unchanged |
| `robots[].chassis` | `direct` (default): `/cmd_vel` drives the simulated motors. `mcu`: `/cmd_vel` goes through the **production** MCU adapter, unchanged, into an ArcSim virtual MCU ([PARITY.md](PARITY.md)) |
| `robots[].input` | `keyboard` (default), `scripted`; `nav` selects autonomy; browser gamepad is an input selection on a running manual scenario, not the planned DT7 preset |
| `robots[].stack.localization` | `truth` (default); `odin_emulated` selects ideal Odin output plus production frame conversion; `production` remains unsupported |
| `faults` | ArcSim-only fault injection per channel (`lidar`, `imu`, `odometry`, `camera`, `aim_command`, `chassis_command`): `dropout`, `latency_s`, noise, `freeze_after_s` (PARITY.md, "Faults"). The dashboard shows a banner while it is on |
| `run.nav_goal` | reserved scenario goal data; current autonomy demonstration sends goals through the dashboard or acceptance checker |
| `robots[].motion` | the opponent: `trajectory` (static, constant, strafe, circle, spin), `amplitude`, `frequency`, `spin_rate`, `speed`, `speed_scale` (rates and frequency are multiplied by it; the launch default is 0.5) |

### The presets

The opponent-practice presets below are a Sentry with Odin1, the real tracker, processor and solver,
the virtual gimbal, and the ideal detector, against the four-plate opponent.
"Line of sight" is checked offline against the arena geometry by
`tests/unit/test_presets.py`.

| File | Title | What it is for |
|---|---|---|
| `sentry_vs_opponent` | Sentry vs opponent (free practice) | the opponent stands still until you drive it |
| `opponent_spin` | Opponent spinning (6 rad/s) | holding aim on changing plates |
| `opponent_strafe` | Opponent strafing | lateral motion at 2 m (1.3 m, 0.5 Hz) |
| `close_range_duel` | Close-range duel (1.1 m) | big plates, fast angular rates; slow spin |
| `long_range_duel` | Long-range duel (4.1 m, diagonal) | small plates; across the field diagonal, clear of the barriers |
| `occluded_target` | Occluded target (behind the blue barrier) | nothing may be detected or aimed at |
| `target_lost_reacquire` | Target lost and reacquired | strafes behind the blue barrier, visible only at one end of its sweep |
| `stationary_defense` | Stationary defence (opponent circles) | hold position; the opponent orbits near the capture point |
| `sensor_dropout` | Degraded detections (30 % dropout, 50 ms latency) | the ideal detector drops and delays frames; the LiDAR is not affected (see `lidar_dropout`) |

Hardware parity and faults (P2, [PARITY.md](PARITY.md)):

| File | What it is for |
|---|---|
| `hardware_parity_smoke` | `chassis: mcu` (the production MCU adapter), camera on, opponent spinning at 3 rad/s: run `./arc parity --drive` against it |
| `lidar_dropout` | 30 % of LiDAR scans lost, the rest 50 ms late |
| `camera_latency` | camera 150 ms late, ideal detections 100 ms late, opponent strafing |
| `gimbal_delay` | every `aim_solution` reaches the gimbal 50 ms late |
| `lost_localization` | odometry noise (0.2 m, 0.1 rad), frozen after 30 s |

`scenarios/planned/` holds scenarios that are written but blocked:
`real_detector_spin`, `real_detector_strafe` and `gamepad_practice`.
The retired navigation/localization placeholder goals are preserved in ROADMAP.md. They are not in the dashboard list.
`./arc check` validates them and prints each blocker.

Others:
- `jetson_autonomy`: production mapping/Nav2/MCU integration in the test arena;
  emulated Odin pose, numeric or map-click navigation goals, no manual driving.
- `check_opponent_spin`, "Acceptance check: opponent spinning (3 rad/s)",
  category `test`: what `./arc check --live` runs by default. Its spin is
  6 rad/s × speed_scale 0.5 = 3 rad/s, the configuration the live checks were
  validated with. It is a different behaviour from `opponent_spin`, not a
  headless copy.
- `sentry_solo`: no opponent.
- `sentry_tournament_duel`, "Sentry Tournament duel": the ARC 2027 Sentry
  Tournament field (below). Our Sentry in the Red Starting Zone (`red_start`),
  the four-plate opponent at `blue_start`'s position. Listed in Developer mode
  only until the team has checked the field; Operator mode is unchanged.

Why `long_range_duel` does not start from the red start: the red barrier
panel blocks the red start's view of the capture point (a test checks this).

### Checks per scenario

`Run Checks` (`./arc check --live`) never loosens a limit. A check a scenario
cannot pass by design is listed as **SKIPPED** with the reason:

| `target_visibility` | Readiness gates | Live checks |
|---|---|---|
| `always` | detections and aim solutions must arrive (45 s) | everything, including `check_gt_detections` (0.01 px, with the opponent briefly paused) |
| `intermittent` | the same, with 120 s | `check_robot_target` and `check_gt_detections` skipped: a fixed window can land while it hides |
| `never` | no detection gates | `check_gt_detections --expect-none` (nothing may be published); `check_robot_target` and the aim-metrics check skipped |

Injected position or angle noise also skips `check_gt_detections`: its 0.01 px
comparison holds only for ideal detections.

### Worlds

A scenario's `world` names an entry in `scenarios/worlds.yaml`: its Gazebo world
file and its named spawns. Each world has its own frame, described in its
`.sdf` header; the 3v3 field (`arc_2026_3v3`) stays the default.

| `world` | File | Field |
|---|---|---|
| `arc_2026_3v3` | `arc_arena.sdf` | ARC 2026 3v3, 12 x 8 m, from the team Onshape CAD |
| `arc_2027_sentry_tournament` | `arc_sentry_tournament.sdf` | ARC 2027 Sentry Tournament, 5 x 5 m (below) |
| `test_arena` | `test_arena.sdf` | 12 x 8 m walled test room with obstacles and ramps |

#### ARC 2027 Sentry Tournament field

From the ARCC Season 2 Events Manual v1.0 (4.2, Figures 4-1 to 4-4). Origin at
the field centre, +X from the Red side to the Blue side, +Y toward the Red
Starting Zone's side, floor top at z = 0.012 as in `arc_arena.sdf`.

- Interior 5.0 x 5.0 m. The 0.1 m perimeter wall stands outside it, 0.5 m above
  the floor (the manual gives no height for this field; 0.5 m is the 3v3 wall).
- Starting Zones, 1.0 x 1.0 m floor markings (visual only): Red x -2.5 to -1.5,
  y 1.5 to 2.5; Blue x 1.5 to 2.5, y -2.5 to -1.5.
- Two bunkers, 1.0 long x 0.17 thick x 0.422 tall, at yaw 0.9273 rad (53.13°):
  left from (-1.1, -0.35) to (-0.5, 0.45), right from (0.5, -0.45) to (1.1, 0.35).
- Point-symmetric about the origin. No Resupply Zone, no other obstacles.

| Spawn | Pose (x, y, yaw) | Where |
|---|---|---|
| `red_start` | (-2.0, 2.0, -0.785) | Red Starting Zone centre, facing the field centre |
| `blue_start` | (2.0, -2.0, 2.356) | Blue Starting Zone centre, facing the field centre |
| `red_cover` | (-1.36, 0.47, -0.785) | behind the left bunker as seen from `blue_start` |
| `blue_cover` | (1.36, -0.47, 2.356) | behind the right bunker as seen from `red_start` |

`start:=red | blue` on this world spawns at its own Starting Zones
(`WORLD_START_POSES` in `sim.launch.py`). The cover poses are 0.615 m from the
bunker face: the robot's footprint is 0.41 m, and the Nav2 collision monitor
stops it when anything is within about 0.52 m, so a pose closer to the bunker
would be reached only partly. From the Starting Zones neither robot can detect
the other (the bunkers block every plate on the diagonal), so the duel declares
`target_visibility: never`. The opponent's spawn is written as
`blue_start`'s position with yaw 0, because the opponent's heading comes from
its motion. Nav2 needs no map file: it maps the field live from the Odin1.
`tests/unit/test_sentry_tournament_world.py` checks the file against this
layout.

![The Sentry Tournament field in Gazebo, from above: our Sentry in the Red
Starting Zone, the four-plate opponent in the Blue one, the two bunkers
between them](images/sentry-tournament-gazebo-top-down.png)

![The dashboard running sentry_tournament_duel: the tactical map follows the
5 x 5 m field, with its Starting Zones, bunkers and cover poses](images/sentry-tournament-dashboard.png)

The tournament's match rules (2 minutes, 400 HP, 250 projectiles, heat limit
260 cooling 30 per second, 120 W, no respawn) are not set yet; the referee
values are the same for every world.

## Resets

None of them uses Gazebo's world reset: that also resets simulation time,
which desyncs the aim stack and its scoring (Veer's controller help says so).

| Reset | CLI | What it does | Keeps |
|---|---|---|---|
| Reset Target | `./arc reset target` | the opponent's own driver service (`/aim_target_driver/reset_target`, the controller's R key): back to its spawn pose, its trajectory from phase 0 | everything else |
| Reset Robot Poses | `./arc reset robots` | commands the Sentry to stop, teleports it to its spawn with Gazebo's `set_pose` service, commands stop again, then Reset Target | simulation time; the aim stack sees one jump in the Sentry's pose |
| Reset Scenario | `./arc reset scenario` | stops the run and starts the same scenario again in a fresh world (a new run folder) | nothing: the only reset that restores everything, including time |
| Reset Metrics | dashboard | the dashboard's aim figures count from now (by CSV row) | the CSV itself; the nodes' cumulative truth-evaluation and tracker figures cannot be reset without restarting them, and the dashboard says so |
| Reset Match | `./arc match reset` | resets the placeholder match state and timer | world, robot poses and simulation time |

Every reset is bookmarked in the run.

## Recording and run summaries

Every run has its own folder, `runs/<time>-<scenario>/`:

| File | From |
|---|---|
| `run.json` | arc: scenario, state, start/stop times, readiness gates, recordings |
| `scenario.resolved.yaml` | arc: the scenario as it ran |
| `backend.log` | the simulator's output |
| `autoaim/run_*.csv` | `aim_metrics.py`: one row per aim solution |
| `events.jsonl` | bookmarks (`./arc mark TEXT`, the dashboard), resets, recording starts |
| `bags/rec-HHMMSS/` | **Start Recording** (`./arc record start`): a ROS bag of `sim.launch.py`'s `BAG_TOPICS` plus the aim topics, without the Odin1 cloud unless `--with-cloud` (~7 MB/s). Stop Recording, or stopping the run, closes it cleanly |
| `bags/launch/` | `metrics.bag: true` in the scenario (sim.launch.py's own recording) |
| `summary.json` | written when the run stops: lock time, aim error mean/p95, hit rate, solutions per second, tracker fps, visible plates, recordings, bookmarks, files |

Lock time is `aim_metrics.py`'s own definition (error under 1.0° held for
0.3 s), recomputed from the CSV, because the node's own summary is not written
when the container is stopped.

`./arc runs` lists runs; `./arc runs show last` prints a summary.

### Replay: what exists, what does not

- **Exists:** browse saved runs; for each, its summary, the aim error over
  simulation time from its CSV, a Play button that steps through that timeline
  at real-time speed, the end of its log, and Open Run Folder.
- **Does not exist yet:** re-creating a run's physics, and playing a bag back
  into a view. A bag can be inspected with ROS tools (`ros2 bag info`,
  `ros2 bag play` into RViz) inside the container; trajectory playback on the tactical map is not implemented.
