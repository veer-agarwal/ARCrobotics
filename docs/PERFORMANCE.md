# Battle performance on a Windows PC (WSL2)

Battle Practice in Match Autonomy (`scenarios/sentry_vs_opponent.yaml`, control mode
`full`) on Veer's PC. Only bottlenecks that were measured are changed, one per
commit, each with its before/after numbers here.

## How it is measured

- `scripts/profile_battle.sh`: the launcher starts the battle through its API (Visual,
  as the dashboard does). Then a 30 s warm-up and a 180 s window (experiments: 20 s
  and 120 s). HP drops below `minimum_hp` at 40 % of the window and is restored at 70 %.
- **RTF:** Gazebo's world statistics; median of 1 s windows.
- **CPU:** the container's processes from `/proc`, in cores.
- **Aim quality:** `scripts/check_battle.sh` auto-aim line: share of `aim_solution`
  with a target, median gimbal-vs-command error, and `/aim/hit`.
- Results are in `~/sentry_battle_runs/<run>/summary.md` on the PC that ran them.

**Machine.** Ryzen 7 9700X (8 cores / 16 threads), 31 GB, RTX 2070 Super (driver 610.88).
WSL2 Ubuntu 22.04 with no `.wslconfig`: 16 threads and about 15.5 GB. Docker Desktop
29 shares that VM. Gazebo renders through Mesa 23.2 D3D12 on the RTX
(`GL_RENDERER = D3D12 (NVIDIA GeForce RTX 2070 SUPER)`). DDS: Fast DDS defaults.

## Baseline (2026-10-28, agx-battle-performance 21996c2)

| Run | RTF median | RTF p5 | Container CPU (cores) | RSS | Nav2 goals |
|---|---|---|---|---|---|
| baseline2-1 | 0.643 | 0.597 | 10.39 | 3.65 GB | 5 succeeded, 1 running; 31 s mean to success |
| baseline2-2 | 0.642 | 0.602 | 10.34 | 3.67 GB | 5 succeeded, 1 running; 31 s mean |

Run to run, RTF agrees within about 0.01. The WSL VM is about 66 % busy, so the CPU
is not saturated. Memory is not a limit: more than 11 GB stays available.

### Where it goes

Per-thread CPU and topic rates in a live battle:

- **`/clock` reaches ROS at about 636 Hz with 50 subscribers.**
  - Gazebo publishes a clock every 1 ms physics step, and the parameter bridge
    passes every one on.
  - Every node on sim time takes every tick in its own thread. Even idle nodes
    use 20-35 % of a core: foxglove_nav_goal 22, fake_referee 23,
    mission_manager 22, occupancy relay 21. About 20 such nodes.
  - Sim-time timers fire on each tick. The ground-truth detector's 1 ms timer:
    56 % CPU.
  - The practice autonomy profile's 100 Hz clock throttle does not apply here.
    The launcher passes `--autonomy-profile` only for `jetson_autonomy.yaml`, so
    the battle runs `validation`.
- **Gazebo server: 125-132 % CPU.** The main thread is not saturated.
- **Other high-rate topics:**

  | Topic | Rate |
  |---|---|
  | `/odin1/cloud_raw` | 9.7 Hz, 13 MB/s, 2 subscribers |
  | `/aim_target/joint_states`, plate poses, `/odin1/imu` | 127 Hz each (200 Hz sim) |
  | `/gimbal/attitude`, `/joint_states` | 64 Hz each |
- **Other large CPU users:**

  | Process | CPU % of a core |
  |---|---|
  | dashboard bridge | 66 |
  | parameter bridge | 63 |
  | aim metrics | 49 |
  | armor truth | 36 |
  | Type C emulator | 34 |
  | swerve controller | 33 |

## Experiments (temporary local changes, not committed)

| Change | RTF median | CPU (cores) | Aim: with a solution / gimbal error / `/aim/hit` |
|---|---|---|---|
| none (baseline) | 0.642 | 10.4 | 80-100 % / 0-2.6 deg (5.9 once) / 99 % |
| E1: POV camera off | 0.660 (+3 %) | 10.4 | not measured |
| E3: ROS `/clock` throttled to 250 Hz (4 ms sim-time steps) | 0.763 (+19 %) | 8.0 | 89 % / 3.2 deg / 95 % |
| E2: ROS `/clock` throttled to 100 Hz (10 ms steps, the practice profile's value) | 0.905 (+41 %) | 6.8 | 73 % / 8.4 deg / 64 % |

- **The clock is the bottleneck.** The POV camera's rendering is not.
- **Throttling `/clock` is a timing-fidelity tradeoff.** ROS nodes on sim time then
  see time in steps of the clock period:
  - the virtual Type C firmware's 5 ms control step and the ground-truth detector's
    1 ms timer slow to the clock rate;
  - stamps from `now()` are quantised.
- **Physics and sensor rates are unchanged.** Gazebo still steps at 1 ms.
- At 100 Hz the aim quality drops clearly (64 % hits). At 250 Hz it stays close to
  the baseline.
- **Not changed without a decision.**

## Changes

### 1. Opt-in ROS clock limit: `ros_clock_hz`

`sim.launch.py ros_clock_hz:=N` (passed through `autoaim_sim.launch.py` and
`combined_sim.launch.py`) bridges Gazebo's clock to `/arc/clock_raw` and has a throttle
publish `/clock` at N Hz. This is the mechanism the practice profile already used,
now general.

- **Default unchanged:** empty, which means every tick, as before. The practice profile
  keeps its 100 Hz. `0` forces every tick.
- **From `./arc`:** `ARC_ROS_CLOCK_HZ=N ./arc` (or `./arc up`) applies it to the runs that
  launcher starts. `scripts/profile_battle.sh` and `scripts/check_battle.sh` take
  `--ros-clock-hz N`.
- **Whether it becomes the default** is a team decision.

| ROS clock | RTF median | RTF p5 | Container CPU | Aim (check): with a solution / gimbal error / `/aim/hit` | Nav2 time to success |
|---|---|---|---|---|---|
| every tick (baseline2-1, -2; check-default) | 0.643 / 0.642 | 0.60 | 10.4 | 100 % / 2.0 deg / 100 % | 31 s |
| 200 Hz (clock200, check-clock200) | 0.795 (+24 %) | 0.625 | 7.7 | 90 % / 3.5 deg / 98 % | 25 s |
| 250 Hz (clock250, check-clock250) | 0.833 (+30 %) | 0.772 | 7.9 | 82 % / 4.8 deg / 91 % | 22 s |

- **Settings:** 180 s windows, Visual, one run each. All checks passed.
- **Variance:** with a throttled clock, RTF varies more from run to run. The 120 s
  experiment at 250 Hz gave 0.763.
- **200 Hz:** matches the Type C firmware's 5 ms control step exactly, and aimed
  slightly better in these runs.
- **250 Hz:** ran slightly faster.
- **Ranking the two** needs repeated runs.

### 2. The dashboard bridge takes the clock once

The bridge is on sim time, and it also subscribed to `/clock` itself, so it took every
Gazebo clock tick twice. That is about 640 extra Python callbacks a second at the
default rate.

- **What replaces the subscription:** a steady 20 Hz timer reads the node's own clock.
  It notes when sim time last advanced (operator inputs need a live clock: 0.3 s
  threshold) and shows sim time.
- **Impact events** take their time from the node's clock directly.

| | RTF median | RTF overall | Container CPU | Bridge CPU |
|---|---|---|---|---|
| before (baseline2-1, -2) | 0.643 / 0.642 | 0.637 / 0.638 | 10.4 | 66 % |
| after (f3-bridge-clock, -2) | 0.664 / 0.664 (+3 %) | 0.655 / 0.656 | 10.4 | 64 % |

The check passed: aim 91 % / 3.6 deg / 96 %.

## Tried and not committed (no measurable effect at the default clock)

| Change | RTF median | Container CPU | Notes |
|---|---|---|---|
| Optimised C++ build (`CMAKE_BUILD_TYPE=Release` in `docker/entry.sh`) | 0.650 | 10.5 | The CV nodes, OctoMap (12 to 10 %) and the shooter plugin barely changed. Their CPU is mostly the ROS client libraries handling `/clock`, which are already optimised. |
| Ground-truth detector without its 1 ms delivery timer when `latency_s` is 0 | 0.646 | 10.4 | Detector CPU 56 to 48 %, total unchanged. |

**Not tried.** Rendering the POV camera only while it is viewed: the dashboard page
requests a POV frame every 160 ms whenever its tab is visible, so it would only help with
the tab hidden. (POV off entirely: +3 %.)

**What still limits the default.** About 50 sim-time nodes each take every Gazebo
clock tick, one subscription each. The only duplicate was the bridge's, removed above.
Removing a subscriber helped. Removing a timer of the same rate did not. That fits the
cost sitting with the publisher (the parameter bridge, one thread at about 57 %),
which sends every tick to every reader. Hence `ros_clock_hz`.
