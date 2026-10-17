# Simulate the Sentry and Odin1

The simulation is the `sentry_sim` package: the Sentry, the arena, and the
simulated Odin1 in Gazebo Harmonic. Its
[README](../../ros_ws/src/sentry_sim/README.md) lists the controls and launch
arguments. This guide runs it in the project Docker image. See
[ADR 0031](../decisions/0031-use-a-gazebo-harmonic-simulation-image.md).
For a one-command start and acceptance test on a PC or a Jetson, see
[Bootstrap the simulation](BOOTSTRAP.md).

The simulation does not start Nav2, the Odin driver, or the MCU bridge.

## Sensor model

`ros_ws/src/sentry_sim/urdf/odin1.urdf.xacro` uses these values from the
Manifold [technical specifications][odin-specifications]:

| Property | Specification | Model |
|---|---|---|
| FOV | 120° H × 90° V | ±60° H, ±45° V |
| Angular resolution | 0.5° × 0.5° | 240 × 180 samples |
| Points per frame | 240 × 180 | up to 43,200 |
| Minimum range | 0.2 m | 0.20 m |
| Maximum range | 30 m at 10 %, 70 m at 90 % reflectivity | 30 m |
| Frame rate | 10 FPS default, 15 FPS maximum | 15 Hz |
| Depth accuracy | ±3 cm at 1σ | Gaussian noise, σ = 0.03 m |

The model also has an IMU at 200 Hz. It does not simulate the self-return
lobes, the driver confidence threshold, device-uptime stamps, or Odin SLAM.
Returns outside the range limits are non-finite points, as in the raw real
cloud. Robot parts inside 0.20 m of the lens can leave an empty patch.

## Frames and topics

The Odin1 is on the yaw turret. It does not pitch.

```text
odom -> base_footprint -> turret_link -> pitch_link
                          turret_link -> odin1_link -> lidar
                                         odin1_link -> imu
```

`turret_link -> odin1_link` must equal `odin1.body_to_imu` in
[`shanghai_sentry.yaml`](../../config/deployments/shanghai_sentry.yaml).
`odin1_link` is the IMU origin. `imu -> lidar` is identity because the factory
extrinsic is not in Git. On a Jetson with a running Odin driver, read it with
`ros2 run tf2_ros tf2_echo imu lidar`.

| Topic | Type | Frame | Rate |
|---|---|---|---|
| `/odin1/cloud_raw` | `sensor_msgs/msg/PointCloud2` | `lidar` | 15 Hz |
| `/odin1/imu` | `sensor_msgs/msg/Imu` | `imu` | 200 Hz |
| `/robot/odometry` | `nav_msgs/msg/Odometry` | `odom` -> `base_footprint` | 50 Hz |

These differ from the real robot, which matters for Nav2 later:

- The cloud and robot odometry topic names match the Part 2 interface.
  The sim image still does not include the project filters or Nav2.
- The real driver owns `odom -> imu -> lidar`. The project adds
  `imu -> turret_link` and a yaw-only `odom -> base_footprint`.
- The simulated `base_footprint` is Gazebo ground truth and tilts on ramps.

## Build

Run these commands on the **host** from the repository root. The x86_64
workstation and the Jetson AGX Orin each build their own image. On arm64 the
first build compiles `ros_gz` and takes longer.

Build the simulation image:

```bash
./scripts/run-sim.sh image
```

The image user gets your `id -u` and `id -g`, so it can write the
bind-mounted workspace. If the image does not exist, `build` creates it
first. Run `image` again after `docker/Dockerfile.sim` changes.

Build the package:

```bash
./scripts/run-sim.sh build
```

Run the static checks:

```bash
./scripts/run-sim.sh test
```

Expected result: the Odin1 mount test passes and `check_model.py` prints
`ALL ... CHECKS PASSED`.

The container builds into `ros_ws/build_docker`, `install_docker` and
`log_docker` through the repository bind mount. Native builds
(`run-autoaim.sh`, `bootstrap.sh --native`) use `ros_ws/build`, `install` and
`log`, so the two never share a CMake cache. Do not copy either between the
workstation and a Jetson.

## Run

On a desktop session:

```bash
./scripts/run-sim.sh sim world:=test_arena start:=custom x:=0 y:=0
```

The default world is `ARENA_VARIANT` in `config/targets.env`; `world:=` overrides it.

The log must show `gz sim` and `OK creation of entity`. If it shows
`ign gazebo`, the image is the old Fortress image; rebuild it.

Expected result:

- Gazebo shows the test arena with the Sentry at the center. The Odin1 is the
  small black box on the left side of the turret.
- RViz shows the robot model and a point cloud of the walls and ramps in a
  120 by 90 degree wedge ahead of the robot. A small empty patch near the
  robot is expected: robot parts inside 0.20 m of the lens block it.

Without a display, for example over SSH on the AGX:

```bash
./scripts/run-sim.sh sim headless:=true
```

Press `Ctrl+C` to stop.

With the auto-aim pipeline on the same Sentry (one world, one robot; CV_Detection needed):

```bash
./scripts/run-sim.sh combined                # see ros_ws/src/sentry_autoaim_sim/README.md, "Combined"
```

`namespace:=red_sentry` (both launches) moves the robot's ROS topics under `/red_sentry` and names its
Gazebo model `red_sentry`: groundwork for several robots. Gazebo topics and TF frames are not prefixed
yet (`sentry_sim/namespacing.py`).

## Validate the Odin1

Keep the simulation running. Run each command from a second **host** terminal.

1. Check the live cloud:

   ```bash
   ./scripts/run-sim.sh check
   ```

   Expected result: `PASS`. The check confirms the frame, rate, point count,
   range, and FOV.

2. Open a shell in the simulation container:

   ```bash
   ./scripts/run-sim.sh shell
   ```

3. In that shell, check the mount:

   ```bash
   ros2 run tf2_ros tf2_echo turret_link lidar
   ```

   Expected result: translation `0.012, 0.164, 0.510` and rotation of about
   `-1.9°, -0.5°, 1.3°` roll, pitch, yaw.

4. From the host, pitch the gimbal:

   ```bash
   ./scripts/run-sim.sh pitch 0.3
   ```

   Expected result: the barrel tilts. `turret_link -> lidar` does not change.

5. Drive the robot:

   ```bash
   ./scripts/run-sim.sh teleop
   ```

   Use `W`/`S`, `Q`/`E`, and `A`/`D`. In RViz with fixed frame `odom`, the
   walls stay in place while the robot and the `lidar` axes move and turn.

   Or drive with `drive_teleop.py` on `/cmd_vel`, which ramps the speed:

   ```bash
   ./scripts/run-sim.sh drive
   ```

   `W`/`S` forward and back, `A`/`D` strafe, `Q`/`E` rotate, Shift boost,
   Space stop, `+`/`-` speed, `C` chase/free camera, Esc quit.
   `drive --legacy` runs `teleop_twist_keyboard` instead (rebuild an older
   image first with `./scripts/run-sim.sh image`).

6. Check the required interfaces while stopped:

   ```bash
   ./scripts/run-sim.sh check-interfaces --mode stopped
   ```

   Expected result: `PASS: Part 2 cloud and odometry interfaces`.

## Part 2 bridge and acceptance

`launch/sim.launch.py` includes `launch/gazebo_bridge.launch.py` once. That
launch starts `ros_gz_bridge/parameter_bridge` with
`config/gazebo_bridge.yaml` and `use_sim_time: true`. The old `bridge.yaml`
is retained for legacy callers and is not loaded by the supported launch.
Do not launch a second bridge beside the simulation.

| Gazebo source | Gazebo type | ROS destination | ROS type |
|---|---|---|---|
| `/odin1/lidar/points` | `gz.msgs.PointCloudPacked` | `/odin1/cloud_raw` | `sensor_msgs/msg/PointCloud2` |
| `/odom` | `gz.msgs.Odometry` | `/robot/odometry` | `nav_msgs/msg/Odometry` |
| `/clock` | `gz.msgs.Clock` | `/clock` | `rosgraph_msgs/msg/Clock` |

The Gazebo sources, controls, joint-state bridge, and TF are unchanged.
There is no `world -> odom` transform or independent chassis/turret yaw joint.
The Odin1 follows the turret, not the pitch joint. Topic compatibility does
not establish compatibility with the hardware navigation frame pipeline.

**Mac — repository root:** run the ROS-independent interface tests:

```bash
python3 -m unittest discover -s ros_ws/src/sentry_sim/test -p test_part2_interfaces.py
```

**Linux/AGX host — repository root:** build and run the package checks:

```bash
./scripts/run-sim.sh build
./scripts/run-sim.sh test
```

Start Gazebo and RViz on a desktop, using the existing test arena:

```bash
./scripts/run-sim.sh sim world:=test_arena start:=custom x:=0 y:=0 chase:=false
```

From another host terminal, open the container shell:

```bash
./scripts/run-sim.sh shell
```

**Container shell:** inspect each actual Gazebo source type:

```bash
gz topic -i -t /odin1/lidar/points
gz topic -i -t /odom
gz topic -i -t /clock
```

Verify ROS destinations and time parameters:

```bash
ros2 topic info /odin1/cloud_raw
ros2 topic info /robot/odometry
ros2 topic info /clock
ros2 param get /parameter_bridge use_sim_time
ros2 param get /robot_state_publisher use_sim_time
ros2 param get /swerve_controller use_sim_time
ros2 param get /wheel_odometry use_sim_time
ros2 param get /rviz2 use_sim_time
ros2 run tf2_ros tf2_echo odom lidar
```

**Linux/AGX host:** use the passive check while a second operator terminal
runs simulation teleop. The checker never sends commands. Collect each sample
on flat floor after steering and acceleration settle. Use `G` in teleop to reduce simulation speed before sampling. Hold the
specified direction, and release controls after the sample.
Each command collects 100 odometry messages and at least two clouds, with a
30-second wall-clock timeout. Motion checks need at least one simulation second.

| Simulation motion | Passive check |
|---|---|
| Forward, `W` | `./scripts/run-sim.sh check-interfaces --mode forward` |
| Left sideways, `Q` | `./scripts/run-sim.sh check-interfaces --mode sideways` |
| Counter-clockwise turn, `A` | `./scripts/run-sim.sh check-interfaces --mode turn` |
| Controls released; robot settled | `./scripts/run-sim.sh check-interfaces --mode stopped` |

The check validates message types, cloud frame/XYZ layout, odometry frames,
finite pose/twist, unit quaternion, and advancing odometry stamps. Motion
checks require matching positive displacement and velocity. Repeat translation
checks at a different heading. Stopped checks reject pose drift above 0.02 m
or 0.03 rad and twist above 0.02 m/s or rad/s. These are smoke-test thresholds,
not a controller accuracy specification.

Run `./scripts/run-sim.sh check` for the separate cloud geometry/rate check.
It checks a point-count ceiling and uses simulation timestamps; it does not
prove spatial density, occlusion, or wall-clock performance.

Remaining AGX acceptance:

- Observe cloud alignment in RViz with fixed frame `odom` while driving and
  pitching the shooter. The turret-to-lidar transform must stay fixed.
- Check objects outside the FOV/range and behind walls in controlled scenes.
- Inspect point density and measure both simulation-time rate and wall-clock
  delivery/real-time factor under AGX load.
- Record videos of cloud, motion, and pose/twist checks. `record:=true` records
  ROS topics, not a screen video.

No live Linux/AGX acceptance is implied by passing the Mac tests. The new arena
archive and CV work are separate from this interface change.

The simulation uses ROS domain 42, so it does not mix topics with a hardware
mode on domain 0. Set `ODIN1_SIM_ROS_DOMAIN_ID` on the host to select another
domain. Do not run the simulation during a hardware test; it adds CPU and GPU
load.

[odin-specifications]: https://manifoldtechltd.github.io/wiki/odin_series/odin1/14.%20Technical%20Specifications_.html
