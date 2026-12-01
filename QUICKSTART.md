# Quick Start

Run the ARC simulator without knowing how it works inside. You need one
terminal. You do not need to clone any other repository, remember any branch,
or know Gazebo.

## What you need

On a Mac (Apple silicon), follow [docs/MACOS.md](docs/MACOS.md) instead of this
section. Windows runs ArcSim inside WSL2; see [docs/WINDOWS_PLAN.md](docs/WINDOWS_PLAN.md).

- Linux with an NVIDIA GPU. Desktop: verify with `nvidia-smi`. Jetson AGX Orin: follow the AGX section below; desktop driver installation is not appropriate for Jetson.
- Docker with the NVIDIA container toolkit.
- Docker access through sudo: run `sudo -v` and `./arc` from the same
  terminal. The launcher reuses that terminal's login for background commands.
  Membership in the `docker` group is not required.
- An SSH key on your GitLab account: `ssh -T git@gitlab.com` greets you by name.
- Python 3 with PyYAML (Ubuntu: `sudo apt install python3-yaml`) and git.
- A web browser. That is the whole user interface: nothing else to install,
  no account.

## 1. Get it (once)

```bash
git clone git@gitlab.com:nyu-robomaster/autonomy/isaac-sim.git arc-sim
cd arc-sim
./arc bootstrap
```

`bootstrap` does three things:

1. Downloads the production code at the exact versions this repository pins:
   CV_Detection (tracker, processor, aim solver) and controls_odin1_nav. They
   land in `deps/`, and you never edit them there.
2. Builds the simulator's Docker image.
3. Builds the simulator, CV packages, and pinned Jetson-side autonomy packages.

The first run takes a while (the image build is the long part). Later runs
reuse the image and rebuild only what changed, about a minute. Run
`./arc bootstrap` again after every `git pull`.

Expected result: `Bootstrap finished.`

## 2. Start it and drive

```bash
./arc
```

That is the whole command:

1. Your browser opens the **ArcSim dashboard**, in **Operator** view (the
   switch in the top bar; **Developer** adds metrics, logs, checks, saved
   runs, rule editing and the engineering tests).

   ![The dashboard when nothing is running: pick a world, pick who drives, press Start](docs/images/dashboard-setup.png)
2. **1. Where and what:** pick a world. **Battle Practice** is our Sentry with
   its simulated Odin1 LiDAR and IMU, the real auto-aim pipeline (CV's
   tracker, processor and aim solver), the simulated gimbal board, and a
   four-plate opponent. **Autonomy Practice** is the obstacle arena for patrol,
   retreat and click-to-navigate. Developer view adds the **Sentry Tournament
   duel** and, under **All scenarios**, the engineering tests: spinning,
   strafing, close and long range, an occluded target, a target that hides
   and reappears, stationary defence, degraded detections
   ([docs/SCENARIOS.md](docs/SCENARIOS.md)).
3. **2. Who drives:** **I drive** (keyboard or gamepad), **Click to go** (click
   the map and Nav2 drives there) or **The robot's strategy** (Match Autonomy:
   the Sentry follows its behavior rules). Then press **Start**. The readiness
   checklist opens and its lines turn to ticks one by one (about a minute):
   simulator, sensors, detection, auto-aim. Under **Advanced** in Developer
   view, **Windows** chooses between **Gazebo and RViz available** (watch and
   drive; open them whenever you like) and **Dashboard only** (no windows; for
   checks and repeat runs).
4. When ready, click **Drive with this keyboard** in the Drive panel on the
   right: hold W/S forward/back, A/D sideways, Q/E turn. Release the keys
   to stop; Space stops and Esc releases control. Switching tabs or leaving the
   browser window releases driving. **Drive from the ./arc terminal** selects the
   original terminal controller instead. Runs where Nav2 drives have no Drive panel.

   ![A running Battle Practice: the map, the robot camera, and the Drive panel](docs/images/dashboard-live-drive.png)
5. Watch it in the dashboard, no other window needed:
   - **Tactical map:** the arena from above, both robots with their headings,
     team labels and trails, the opponent's armor plates (green while the camera
     sees armor), where the gimbal points. In dashed outline: where the CV stack
     *thinks* the opponent is. Solid is the simulator's truth.
   - **Robot camera:** what the Sentry's camera sees, as an inset on the map;
     **Swap with map** makes it the large view. Runs without a camera list it
     under **Not used in this run** with the reason.
   - **Health, ammo, heat and the match timer** above the map, and **Match
     controls** on the right. They are a **placeholder**, not a referee: no
     damage is simulated, HP, ammo and heat are only what you set by hand, and
     no official rule values exist yet (`rules/arc2026.yaml`).
6. Practise. Under **More**, below the map:
   - **Resets:** Reset Target, Reset Robot Poses and Reset Scenario put
     things back without restarting `./arc`.
   - **Recording:** Start Recording records a ROS bag into the run's folder;
     Add bookmark marks a moment ("lost lock here").
   - **Runs:** the summary of the run you just did: aim error, how often the
     aim was on the plate, lock time, tracker fps.
7. In **Developer** view, also under More: live metrics, the log, Run checks,
   Reset Metrics, and every saved run with its aim-error timeline (Replay Last
   Run, Open Run Folder). When a run ends the page shows them as a review, with
   **Start again**.

The layout before this one is still available: add `?classic=1` to the address, or
press **Classic** at the right of the More bar ([docs/DASHBOARD.md](docs/DASHBOARD.md#classic-layout)).
The labels below in this guide are the new layout's; the classic layout keeps its own
("Browser WASD", "Start Simulation", "Controls source").

Gazebo runs headless (no window) to save the GPU. To see the world, press
**Open Gazebo** or **Open RViz** in the dashboard (More, Gazebo / RViz). They open on the running
simulation, and you can close them any time; the simulation keeps running.

**Terminal controller keys** (driving in the browser uses only the Sentry keys described above):

| Key | Does |
|---|---|
| `W` `S` / `A` `D` | Sentry forward/back / sideways |
| `Q` `E` | Sentry turn |
| `I` `K` / `J` `L` | opponent forward/back / sideways (it takes over at once) |
| `U` `O` | opponent turn |
| arrow keys | spin the opponent |
| `1`–`5` | opponent trajectory: 1 static, 2 constant, 3 strafe, 4 circle, 5 spin |
| `M` | opponent manual mode; `P` pause; `R` reset |
| `Space` | stop both |
| `+` / `-` | speed |
| `H` | help |
| `Esc` | close the controller (the simulation keeps running; press Enter to reopen it) |

While you drive, the Sentry's gimbal follows the opponent's plates by itself.
That is the real aim solver at work.

## 3. Check it works

With a simulation running, in Developer view press **Run checks** under More, then
**Run Checks**. It checks:

- clock, rates, the TF tree and real-time factor;
- the LiDAR cloud and odometry;
- all four plates;
- aim solutions;
- that the production aim nodes read no simulator truth;
- the ideal detections against an independent projection, with the opponent
  briefly paused (that check's 0.01 px limit holds only for a still target);
- that aim metrics are logged.

The result appears beside the button and in Logs: `LIVE CHECKS PASSED`.

## 4. Stop it

Press **Stop** at the top right of the page, or `Ctrl+C` in the `./arc` terminal.
`Ctrl+C` also closes the dashboard. Closing the browser tab does not stop
anything.

Each run leaves its log and aim-metrics CSVs in `runs/<time>-<scenario>/`.

### Two PCs on one network

Every scenario runs on ROS domain 42, and the container shares the PC's network, so two
PCs on one network hear each other's topics. Give one of them its own domain: add

```bash
export ARC_ROS_DOMAIN_ID=43
```

to `~/.bashrc` on that PC and open a new terminal. Every `./arc` command there then uses
domain 43 and Gazebo partition `arc_43`; the start line prints `domain 43`. Set it in
`~/.bashrc`, not in one terminal, so `./arc`, `./arc up` and `./arc view rviz` agree.

## For developers and CI: the same thing without the page

The dashboard only runs these commands for you; they all still work directly.

```bash
./arc up scenarios/sentry_vs_opponent.yaml --drive          # start + controller here; Esc stops it
./arc up scenarios/sentry_vs_opponent.yaml --detach         # start, return when ready
./arc control                                               # the controller for a running world
./arc up SCENARIO --headless                                # Headless / Testing: no windows (CI, SSH, the AGX)
./arc up SCENARIO --debug-gui                               # Gazebo and RViz windows from the start
./arc view gazebo       # or: ./arc view rviz                                    # open a window on the running world
./arc reset target      # or: robots / scenario                      # see docs/SCENARIOS.md, "Resets"
./arc record start      # optional --with-cloud; finish with ./arc record stop   # ROS bag and bookmarks, in the run folder
./arc runs; ./arc runs show last                            # saved runs and their summaries
./arc check --live scenarios/check_opponent_spin.yaml       # unit tests + a headless start + live checks + stop
./arc parity            # optional --static or --drive                           # real-vs-simulated interface report (docs/PARITY.md)
./arc test                                                  # simulator package tests, in the image
./arc down                                                  # stop, from any terminal
./arc status            # optional --json                                       # what is running; deps at their pins
./arc scenario validate my.yaml                             # check a scenario file
./arc launcher --no-browser --port 8766                     # the page over SSH (forward the port)
```

A scenario says what happens, never how it is watched: any scenario runs
Visual (the default) or `--headless`.

## What is real, what is simulated, what is missing

- **Real:** CV_Detection's tracker, processor and aim solver, unchanged; with
  `chassis: mcu` (main practice, hardware smoke and autonomy), also the production MCU chassis
  adapter, talking its serial protocol to a virtual MCU.
- **Simulated:** the chassis board and motors, the gimbal board, the Odin1,
  the arena, the opponent.
- **Idealized:** the detections come from simulator truth, not a camera
  image; odometry is ground truth.
- **Autonomy:** production cloud filters, OctoMap, Nav2 and MCU adapter run in
  `jetson_autonomy`; live obstacle navigation passed on the development host.
  Odin pose is explicitly emulated and LiDAR range noise is disabled for this baseline.
- **Missing:** physical Odin SLAM, mission-to-goal dispatch, the real detector on images, more than one Sentry,
  automatic damage/HP, ammo, heat, the referee and match logic. Manual physical
  shooting and impact reporting are optional; build with `./arc bootstrap --shooter`.

The full list is [CURRENT_STATUS.md](CURRENT_STATUS.md); interface by
interface, [docs/PARITY.md](docs/PARITY.md) or `./arc parity --static`.
Scenarios whose title starts with "Fault:" inject sensor or command faults on
purpose; the dashboard shows an orange banner while they run.

## When something goes wrong

| You see | Why | Do this |
|---|---|---|
| `Docker needs sudo on this machine` | no cached sudo login in this terminal | run `sudo -v`, then `./arc` in that same terminal |
| `... is not checked out` | bootstrap has not run | `./arc bootstrap` |
| `The ArcSim image or workspace is not built` | bootstrap was cut short | `./arc bootstrap` |
| `A simulation is already running` | an earlier run is still up | `./arc down` |
| `The controls_odin1_nav simulator ... is running` | the old simulator is up on the same ROS domain | stop it (Ctrl+C in its terminal) |
| Two PCs on one network show each other's robot, or data jumps | both run on ROS domain 42 and hear each other | on one PC add `export ARC_ROS_DOMAIN_ID=43` to `~/.bashrc`, open a new terminal, `./arc down`, start again |
| `ARC_ROS_DOMAIN_ID=...: use a whole number from 0 to 101` | the domain set for this PC is not a usable one | fix or unset the variable |
| `gate ... failed` | the world started but data is not flowing | read the log lines printed under the error; the full log path is printed at start |
| `This scenario opens windows, but there is no DISPLAY` | `--debug-gui` over SSH | drop `--debug-gui`; the dashboard works over SSH (`./arc launcher --no-browser`, forward the port) |
| Open Gazebo / Open RViz is greyed out: "started as Dashboard only" (classic layout: "Headless / Testing mode") | the run was started headless | stop it and start it again with Windows set to **Gazebo and RViz available** (classic: **Visual / Interactive**) |
| Open Gazebo / Open RViz is greyed out: "started without a desktop display" | the run was started over SSH or from a terminal without a desktop | stop it and start it again from your desktop session |
| **Open Gazebo** says it exited at once | Gazebo's GUI could not start (graphics) | its log is `runs/<run>/gazebo_window.log`; `--debug-gui` shows whether windows work at all |
| the page shows a red box after Start | the start failed | the box gives arc's reason; the log below it has the details |
| the keys do nothing | no manual input owner, a text field has focus, or Nav2 owns driving | choose Drive with this keyboard and focus the page outside text fields; for the terminal controller focus the launcher terminal; autonomy uses navigation goals |
| the page says "ArcSim is not answering" (classic layout: "Lost contact with ArcSim") | `./arc` was stopped | run `./arc` again |
| the page says "The dashboard bridge is not answering" and the map is stamped OLD DATA | the bridge in the container stopped; the simulation may still be running | press **Stop**, then Start again |
| dependency is dirty or not at its pin | Stable refuses mutable dependencies | preserve the changes; use a separate clean pinned checkout for Stable or select the existing Controls checkout in Local Development |
| `nvidia-smi`: `Driver/library version mismatch` | the NVIDIA driver updated but the old one is still loaded | reboot |
| a scenario error | the file does not match `scenarios/schema.json` | the message names the field |

## Test an existing Controls checkout

The dashboard's **Controls code** choice (Setup, Advanced, Developer view; "Controls
source" in the classic layout) has two modes:

- **Pinned version (Stable):** clean dependencies at `arc.repos` pins; external environment overrides
  are ignored for this explicit mode. A dirty/non-pinned checkout is refused without
  changing its branch or files.
- **My local checkout (Local Development):** enter the absolute path to your existing
  `controls_odin1_nav` checkout. Uncommitted and untracked package edits are included.
  The checkout is mounted read-only at the same production path inside Docker.
  CV stays pinned. Nothing is copied into `deps/` and no Git checkout/push occurs.

Stop the current simulation, choose Local Development and your checkout, then Start.
The first start builds a separate workspace under `workspace/local/<checkout-id>/`.
Subsequent starts hash the three Controls package trees and rebuild only changed
packages (plus downstream Controls packages when interfaces change). An unchanged
checkout skips rebuilding. Source edits made during a build cause startup to fail;
stop before editing, then Start again. Reset Scenario retains the chosen source mode.
New external package dependencies still need explicit image/build dependency support.

For a controlled demonstration, select **Autonomy Practice**, enable **Demonstrate
production speed limit: 0.1 m/s**, and click **Verify local autonomy and stop**.
This applies a ROS parameter to the actual production MCU adapter, without editing
production source. The operation checks the read-only Docker mount, adapter source
hash/PID, mapping executable, live parameter and command limiting, then checks goal
completion/clearance/stopping in Gazebo and shuts down. Inspect progress in the
existing dashboard log. Results are in `runs/<run>/local-controls-verification.log`,
`run.json` and `navigation/`. It must report PASS before claiming live verification.
This local-development verification has not yet been run in Gazebo on this checkout.

The dashboard reports the active source path, commit and tracked dirty state.
`run.json` also stores package hashes, adapter hash, workspace and demonstration
parameter. Local mode is intentionally mutable and is not called reproducible;
keep the saved hashes with test results. Stable builds stay separate. Legacy CLI
`ARC_DEP_CONTROLS_ODIN1_NAV` overrides still exist, but are not the dashboard's
Stable mode. `./arc bootstrap` brings the Docker image up to date (unchanged
layers are reused, so it takes seconds); choosing Local Development does not
rebuild the image.

## Jetson AGX Orin: native ARM64 setup

**Status:** the operator reports physical AGX startup and autonomy acceptance
passing on 2026-10-26. Interactive performance remains poor; see the consolidated
[performance investigation](docs/BENCHMARK.md#agx-slowdown-investigation).
Target JetPack 6 / L4T 36 (Ubuntu 22.04 host); other JetPack releases are unverified.
ROS 2 Humble and Gazebo Harmonic stay inside Docker; do not install host ROS or
replace JetPack's graphics drivers for this simulator.

On the AGX, provide Docker Engine with Compose v2, the JetPack-compatible NVIDIA
Container Toolkit, git, Python 3/PyYAML, and GitLab SSH access. Use NVIDIA's
[AGX Docker setup](https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/latest/setup_docker.html)
for the installed JetPack version. Keep Docker sudo-only; skip its optional
Docker-group instructions. ArcSim selects `runtime: nvidia` explicitly, so changing
the daemon's default runtime is unnecessary. If the toolkit is installed but the
runtime is unregistered, configure it once (restart Docker only when other
containers may safely stop):

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
sudo apt install git python3-yaml x11-xserver-utils
```

Clone the team-reviewed ArcSim revision into a fresh AGX directory using the
repository URL in step 1. When testing unpublished work, transfer the working
source tree to a fresh directory with your normal file-transfer tool; omit `.git`,
`deps`, `workspace`, `runs` and Python caches. Record the source revision and edits
with the result. Do not copy x86 workspace binaries or images to ARM64.

Dependencies are fetched from their pins on the AGX. Allow space for native C++
builds and logs (40 GB free is a planning allowance, not a measured minimum).

In an AGX terminal, run:

```bash
cd ~/arc-sim
sudo -v
./arc bootstrap
./arc check --autonomy
```

Native ARM64 builds default to two compiler jobs and one package at a time to
limit memory pressure. Set `ARC_BUILD_JOBS=1` for a lower-memory build, or increase
it only after measuring available RAM. The same setting applies to the image's
`ros_gz` source build and Stable/Local workspaces. Build products carry an
architecture marker; copied x86 binaries are rejected without deleting them.
Select a fresh `ARC_WORKSPACE_DIR` if the workspace belongs to another architecture.

The autonomy report records architecture, kernel, OS/L4T, NVIDIA package/toolkit
versions, memory/storage, power-mode/tegrastats availability, Docker/Compose and
container package versions. Missing tools are recorded as unavailable. A registered
GPU runtime alone does not prove EGL rendering or acceptable performance; inspect
the sensor/navigation result and benchmark on the actual AGX.

Bootstrap builds natively for ARM64. `docker/Dockerfile` builds pinned `ros_gz`
from source on ARM64, then `docker/entry.sh` builds the production and simulator
packages. Expect a longer first build than x86; a successful image build alone
does not verify GPU rendering. The acceptance command exercises GPU LiDAR,
camera, mapping, navigation around the box, the production MCU path, and shutdown.
It saves logs and snapshots under `runs/*autonomy-verification*/`.

For a local AGX desktop, run `./arc`, select **Autonomy Practice** and **Click to go**,
and Start. Use goal **(1.2, -0.7)**. Open Gazebo/RViz from the dashboard.
For an SSH-only session, forward the dashboard from your laptop:

```bash
ssh -L 8766:127.0.0.1:8766 USER@AGX
```

In that SSH session:

```bash
cd ~/arc-sim
sudo -v
./arc launcher --no-browser --port 8766
```

Open the full token-bearing URL printed by the launcher in your laptop browser.
Choose Windows: Dashboard only (Headless / Testing); the map and robot camera remain available, but remote Gazebo/RViz
windows require a desktop session. Keep the SSH session open. Stop with the
dashboard's Stop button or `./arc down` on the AGX. Headless still requires GPU
rendering for LiDAR and camera. If startup reports software rendering or a GPU/EGL
error, inspect the saved run log and JetPack/runtime setup before claiming a pass.
Do not bypass safety gates or change Docker socket permissions.

## Jetson autonomy demonstration

Use the same prerequisites above. Run the consolidated verification operation from your sudo-authenticated terminal:

```bash
./arc check --autonomy
```

It refreshes the existing Docker image, builds the pinned production packages,
starts the autonomy scenario, checks live processing/TF/Nav2, submits a navigation
goal around the test arena's box, records results under `runs/*autonomy-verification*/`,
and shuts down. A failed check is a failed demonstration, not a localization pass.
No physical Odin or controller is required. Docker remains sudo-only.

For interactive navigation, start the normal workspace:

```bash
./arc
```

Select **Autonomy Practice** and **Click to go**, and press **Start**. The dashboard
shows the tactical map and, with Full diagnostics, the robot camera. The **Go to a
point** panel shows the pose source and whether the map is available. Once
mapping is visible, use the default goal **X=1.2, Y=-0.7** and press **Go**.
Alternatively, tick **Click map to navigate** and click a clear destination on the
tactical map. The marker appears at once and then says what became of the goal:
sent, Nav2 driving, arrived, canceled or failed; goals face +X. The Sentry starts at (-1.8, -1.5) and should navigate around the green box.
Goals must be in observed free space. Unknown space remains forbidden by the
production planner. Use **Open RViz** to see `/map`, `/plan`, point clouds and TF;
RViz's **2D Goal Pose** also feeds the existing production goal interface.
Use the dashboard **Stop** or `./arc down` to stop all processes. Manual keyboard
and gamepad driving are disabled while Nav2 owns this scenario.

This integration baseline uses zero added LiDAR range noise. The previous 3 cm
Gaussian standard deviation produced false floor obstacles above the production
5 cm obstacle threshold. Production collision protection stays enabled; passing
this baseline will not establish noisy-sensor robustness.

What runs unchanged: the pinned `controls_odin1_nav` cloud filters, restamper,
`planar_robot_frame.py`, calibrated OctoMap, occupancy relay, Nav2 node definitions
and deployment-derived geometry, goal interface, MCU adapter, and mission manager.
ArcSim loads their existing launch descriptions with simulation-time overrides.
The hardware-only nested bring-up is replaced within ArcSim's existing launch:
`run-managed.sh` / `run.sh` would otherwise start a separate Docker container,
claim USB hardware, and require a sealed Odin `.bin` map. They are not executed
inside the simulator. No production repository is modified.

**Localization is simulated Odin1 output, not the onboard estimator.** Gazebo pose
is consumed only by the named device emulator, which publishes Odin-origin pose,
odometry and TF. The production planar-frame node publishes `/robot/odometry`.
A standard ROS `topic_tools` relay delivers the unchanged production odometry
to Nav2 with reliable QoS; the production publisher remains best-effort.
The live occupancy grid comes from real production OctoMap processing simulated
rays; there is no prefilled truth occupancy map. No Odin `.bin` is fabricated.
Drift, onboard SLAM, relocalization, USB/firmware behavior, and factory IMU/LiDAR
extrinsics are not validated. The simulated IMU/LiDAR extrinsic remains the
model's documented approximation.

The real mission manager starts enabled and reports `WAITING_FOR_STATE` without
referee inputs. It has no production mission-to-Nav2 dispatcher; operator goals
are intentional. Shooting and referee integration are outside this scenario.
Physical AGX startup and autonomy acceptance have been reported passing.
Interactive performance and the latest optimizations still require device measurements.
