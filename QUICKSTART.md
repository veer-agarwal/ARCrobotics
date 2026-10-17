# Quick Start

Launch the ARC simulator without knowing how it works inside. Every command
runs on your own computer, in one terminal.

## What you need

- Linux with an NVIDIA GPU and its driver working (`nvidia-smi` prints your GPU).
- Docker with the NVIDIA container runtime.
- Your user in the `docker` group. Check with `docker info`. If it says
  "permission denied", run `sudo usermod -aG docker $USER`, then log out and
  back in.
- An SSH key on your GitLab account (`ssh -T git@gitlab.com` greets you by name).
- Python 3 with PyYAML (Ubuntu: `sudo apt install python3-yaml`) and git.

## 1. Get it (once)

```bash
git clone git@gitlab.com:nyu-robomaster/autonomy/isaac-sim.git arc-sim
cd arc-sim
./arc bootstrap
```

`bootstrap` downloads the robot, CV and simulator repositories at the exact
versions this repository pins, then builds the simulator's Docker image. The
first run takes a while (about a minute of downloads, then the image build).
Later runs take seconds.

Expected result: `Bootstrap finished.`

## 2. Start the simulator

```bash
./arc up
```

Expected result: after a minute or two the readiness gates pass one by one,
then `READY`. A Gazebo window shows the 2026 arena with the Sentry in the Red
starting zone, and RViz shows its LiDAR cloud.

To drive it with the keyboard in the same terminal, start it this way instead:

```bash
./arc up --drive
```

`W`/`S` forward and back, `A`/`D` sideways, `Q`/`E` turn, `Esc` quits and
stops the simulator.

## 3. Check it works

```bash
./arc check --live
```

This runs the repository's tests, starts a world without a window, runs the
team's existing simulator checks against it, and stops it again.

Expected result: `ALL CHECKS PASSED`.

## 4. Stop it

Press `Ctrl+C` in the terminal running `./arc up`, or run this from any terminal:

```bash
./arc down
```

## Other scenarios

```bash
./arc up scenarios/sentry_solo_headless.yaml     # no window: SSH, the AGX
./arc scenario validate my_scenario.yaml         # check a scenario before running it
```

## When something goes wrong

| You see | Why | Do this |
|---|---|---|
| `Docker needs sudo on this machine` | you are not in the `docker` group | enter your password, or fix it as in "What you need" |
| `controls_odin1_nav is not checked out` | bootstrap has not run | `./arc bootstrap` |
| `The Gazebo image or workspace is not built` | bootstrap was cut short | `./arc bootstrap` |
| `A simulation is already running` | an earlier run is still up | `./arc down` |
| `gate clock failed` or `gate lidar failed` | the world started but data is not flowing | read the log lines printed under the error; the full log path is printed at start |
| `has uncommitted changes; not touching it` | you edited a file under `deps/` | commit, stash or delete that change |
| `nvidia-smi`: `Driver/library version mismatch` | the NVIDIA driver updated but the old one is still loaded | reboot |
| a scenario error | the file does not match `scenarios/schema.json` | the message names the field |

`./arc status` shows what is running and whether each dependency is at its
pinned version.
