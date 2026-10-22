# Migration history and preserved fallback

This records the original import and fallback, not current setup instructions.
Use [Quickstart](../QUICKSTART.md) for ArcSim. Commands under Fallback apply only
to the separate Controls checkout; no production cleanup is authorized by this guide.

ArcSim is the home of all simulation-only code. Production code stays in its
own repositories and is fetched by `./arc bootstrap`. Simulation code is code
that exists only because we simulate. Production code is code that runs on
the real robot.

This page records how the move was done, what changed afterwards, and what
is left before `controls_odin1_nav` can drop its copies.

## Source

| | |
|---|---|
| Repository | `controls_odin1_nav` |
| Branch, commit | `combined-sim`, `e496d033d9a8db16b6d792316210add5a8757322` |
| Paths | `ros_ws/src/sentry_sim`, `ros_ws/src/sentry_autoaim_sim` |
| Into | `simulation/sentry_sim`, `simulation/sentry_autoaim_sim` |

`e496d03` changes no production file relative to ArcSim's controls pin
`673be11` (`git diff 673be11 e496d03` touches only simulator paths), so the
controls pin did not move.

## How: history kept

The import was done in a scratch clone. Nobody's working copy of
`controls_odin1_nav` was touched.

```bash
git clone --branch combined-sim --single-branch git@gitlab.com:nyu-robomaster/autonomy/controls_odin1_nav.git import
cd import && git checkout -b import e496d03
git filter-branch --prune-empty --index-filter '
  git ls-files -s -z | sed -z -n -E "s#\t(ros_ws/src/)(sentry_sim|sentry_autoaim_sim)/#\tsimulation/\2/#p" \
    | GIT_INDEX_FILE="$GIT_INDEX_FILE.new" git update-index -z --index-info
  if [ -f "$GIT_INDEX_FILE.new" ]; then mv "$GIT_INDEX_FILE.new" "$GIT_INDEX_FILE"; else git read-tree --empty; fi' import
# in ArcSim, on branch migrate-sim-packages (from arc-sim):
git fetch ../import import:refs/arc-import/controls-e496d03
git merge --allow-unrelated-histories --no-ff refs/arc-import/controls-e496d03
```

The result:

- 59 commits with their original authors, dates and messages (54 by Veer
  Agarwal, 5 by Kaylie). The filtered tip is `6257e73`.
- The merge commit `24369d5`.
- The imported trees are byte-identical to the source: tree hashes
  `f904e8c` (`sentry_sim`) and `40de4ed` (`sentry_autoaim_sim`) equal
  `e496d03:ros_ws/src/...`.
- `git log` and `git blame` on `simulation/...` show that history directly.

### Re-importing later controls commits

`filter-branch` is deterministic, so this re-import produces the same SHAs for
the commits already imported:

1. Run the same filter on a newer controls commit.
2. `git merge` the result.

Only the new commits come in. Use it if simulator commits land in
`controls_odin1_nav` before the cutover. After the cutover, simulator changes
are made here only.

## Edits after the import

`tests/unit/test_migration.py` fails if `simulation/` differs from `6257e73`
in any file not listed here.

| File | Change | Why |
|---|---|---|
| `simulation/sentry_sim/test/test_odin1_mount.py` | reads the deployment profile from `SENTRY_DEPLOYMENT_PROFILE`, default `deps/controls_odin1_nav/config/deployments/shanghai_sentry.yaml` | the calibration source is production config and stays in controls |
| `simulation/sentry_autoaim_sim/test/test_typec_fixture.py` | default `CV_DETECTION_DIR` is ArcSim's `deps/CV_Detection` | the repository layout changed |
| `simulation/sentry_autoaim_sim/test/test_control.py` | four tests of controls' `scripts/run-autoaim*.sh` and `lib/control_mode.sh` removed | those wrappers are not part of ArcSim; `tests/unit/test_gazebo_backend.py` and `test_lifecycle.py` cover arc's controller instead |
| `simulation/sentry_autoaim_sim/scripts/autoaim_control.py` | usage text names `./arc` | text only |
| `simulation/sentry_autoaim_sim/launch/combined_sim.launch.py` | docstring names `./arc` | text only |
| `simulation/sentry_autoaim_sim/launch/autoaim_sim.launch.py` | docstring and one log line name `./arc control`; P2: argument `aim_command_topic` (empty: unchanged) remaps the Type C emulator's `/aim_solution` input, and `chassis_cmd_topic`, `raw_sensor_topics` pass through to `sim.launch.py` | text; P2 hardware/fault layer (`docs/PARITY.md`) |
| `simulation/sentry_sim/launch/sim.launch.py` | P2: argument `chassis_cmd_topic` (default `/cmd_vel`: unchanged) remaps `swerve_controller`'s input, so the virtual MCU behind the production chassis adapter can drive it; `raw_sensor_topics` (default empty: unchanged) bridges the listed sensor topics under `/arc/raw` for the fault relay | P2 hardware/fault layer (`docs/PARITY.md`) |
| `simulation/sentry_autoaim_sim/package.xml` | comment: CV_Detection comes from `deps/` | comment only |
| `simulation/sentry_sim/README.md`, `simulation/sentry_autoaim_sim/README.md` | a note at the top: run through `./arc`; `./scripts/...` commands are the fallback's | text only |
| `simulation/README.md` | new: the package list and ownership map | new file |

No model, world, plugin, node or parameter changed. The only launch logic added is the three P2
arguments above, and their defaults reproduce the imported behaviour exactly.

## What replaced the controls tooling

| controls_odin1_nav | ArcSim |
|---|---|
| `docker/Dockerfile.sim` stages `dev` + `autoaim` | `docker/Dockerfile` (one stage; same packages) |
| `docker/compose.sim.gpu-{runtime,cdi,wsl}.yaml` | `docker/gpu-*.yaml` |
| `config/targets.env` (simulation keys) | `docker/versions.env` |
| `compose.sim.yaml` service `autoaim` | `docker/compose.yaml` service `sim` |
| `scripts/run-autoaim.sh build` | `docker/entry.sh build` (same package set) |
| `scripts/run-sim.sh sim` / `combined` | `./arc up <scenario>` |
| `scripts/run-sim.sh drive` / `control` | `./arc up --drive`, `./arc control` |
| `scripts/smoke_test.sh`, `run-sim.sh check`, `check-interfaces` | `./arc check --live` |
| `scripts/lib/targets.sh` GPU detection, `lib/display.sh` | `arc_sim/hostgpu.py` |
| `sentry_sim/test` via `run-sim.sh test` | `./arc test` |

ArcSim uses its own names: image `arc-sim:humble`, container `arc-sim`, Gazebo
partition `arc_<domain>`, and workspace `workspace/`. So it never shares or
overwrites the fallback's images (`robomaster-nav:*`), container
(`ultraviolet-sentry-sim`) or build directories. `./arc up` refuses to start
while the fallback's container runs, because both use ROS domain 42.

## Fallback

`controls_odin1_nav` `combined-sim` and CV_Detection `gazebo-sim-CV` are
unchanged and keep working:

```bash
cd controls_odin1_nav            # combined-sim, e496d03
./scripts/run-autoaim-docker.sh image && ./scripts/run-autoaim-docker.sh build
./scripts/run-sim.sh combined    # terminal 1
./scripts/run-sim.sh control     # terminal 2
```

Stop any ArcSim run first (`./arc down`).

To abandon the migration, switch ArcSim back to `arc-sim`. The
`migrate-sim-packages` branch is local until someone pushes it.

## Still in controls_odin1_nav (wave 2)

These are simulator-only, so they also move. They stay in controls until each
has an ArcSim replacement, and they remain the fallback until then:

- The Jetson prebuilt image: `Dockerfile.sim` stage `runtime`,
  `scripts/build_image.sh`, `bootstrap.sh` sim profiles, `start-sim-agx.sh`,
  `compose.sim.yaml` `sim-desktop` and `sim-jetson`.
- DDS split host: `scripts/dds_peers.sh`, `config/dds/fastdds_peers.xml.in`,
  `docker/compose.sim.dds-peers.yaml`.
- Windows launchers: `scripts/windows/*.bat`.
- The rendered aim camera mode (`camera_mode:=gazebo`,
  `detection_source:=rendered`). The package supports it; `./arc` does not
  expose it yet.
- `ros_ws/src/arc_sim_field_and_camera.zip`, which holds the Nav2 arena map
  (roadmap P1.8).
- `docs/simulation/*`, `docs/MR_*-sim.md`. ADRs 0031–0034 stay where they
  are, as that repository's history.

## Cutover checklist

The later MR in `controls_odin1_nav` removes its copies. It needs all of these
first:

1. ArcSim's acceptance tests pass on this branch: `./arc bootstrap`,
   `./arc check`, `./arc test`, both `--live` checks, and a manual drive.
2. Wave 2 is done, or each remaining item is explicitly dropped.
3. The ArcSim branch is merged and pushed by its maintainer.
4. Veer agrees, and no open controls MR still changes the simulator packages.
   Otherwise, re-import them first (see above).
5. Only after explicit approval and a separate Controls review, remove `ros_ws/src/sentry_sim`,
   `ros_ws/src/sentry_autoaim_sim` and the wave-2 files. Point
   `docs/simulation/` to ArcSim.
