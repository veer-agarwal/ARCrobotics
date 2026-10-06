# sentry_sim

Gazebo sim of our Sentry robot with the Odin1 lidar. Made this so we can test the nav code without the real robot.

What's in it
- the arena (12x8m field with ramps, high ground, bumpy road)
- the sentry (real dimensions from the CAD, drives with 4 swerve wheels, gimbal pitch works)
- a fake Odin1 lidar + IMU on the turret in the right spot
- keyboard controls

## Setup (Ubuntu 22.04, ROS2 Humble, Gazebo Harmonic)

```bash
sudo apt install ros-humble-ros-gzharmonic ros-humble-xacro ros-humble-robot-state-publisher ros-humble-rviz2 ros-humble-tf2-tools ros-humble-rqt-image-view
mkdir -p ~/sentry_ws/src && cd ~/sentry_ws/src
git clone <this repo> sentry_sim
cd ~/sentry_ws && colcon build --symlink-install
source install/setup.bash
```

## Run it

```bash
ros2 launch sentry_sim sim.launch.py
```

Gazebo and RViz open with the robot in the red start zone. The Gazebo camera follows the robot from behind like a driving game. Press V in the teleop to cycle camera views: chase -> first-person (a window with the robot's camera) -> free -> chase. The robot camera is on by default whenever the GUI is on.

Drive it (new terminal):

```bash
source ~/sentry_ws/install/setup.bash
ros2 run sentry_sim wasd_teleop.py
```

| key | does |
|---|---|
| W / S | forward / back |
| A / D | turn left / right |
| Q / E | strafe left / right |
| R / F | gimbal up / down |
| Shift | go faster |
| Space | stop |
| T / G | speed up / down |
| C | center gimbal |
| V | cycle camera: chase -> first-person -> free |
| Esc | quit |

## Other drivetrains

Wafleem asked for these for future robots. Same arena, same controls, different wheels:

```bash
ros2 launch sentry_sim sim.launch.py drive:=swerve    # default, what the sentry actually has
ros2 launch sentry_sim sim.launch.py drive:=mecanum
ros2 launch sentry_sim sim.launch.py drive:=xdrive    # 4 omni wheels at 45 deg (axles point at the centre)
```

## Realistic robot model (CAD meshes)

The turret and gimbal can be drawn with the real parts from the Onshape CAD instead of boxes. The meshes come
from an Onshape API export, `sentry_cad_meshes.zip` (manifest + one glTF per part, metres), which lands in your
Downloads folder. Then, from the package folder:

```bash
python3 scripts/import_cad_meshes.py --to-stl     # finds the zip in Downloads, unpacks to meshes/cad/, converts to STL,
                                                  # writes urdf/sentry_visuals.xacro (needs: pip install trimesh)
cd ~/sentry_ws && colcon build --symlink-install  # so the installed package sees the meshes
ros2 launch sentry_sim sim.launch.py              # CAD visuals on automatically once meshes/cad/manifest.json exists
```

`cad_visuals:=false` brings the box model back (also for `drive:=mecanum|xdrive`, whose SDF gets the same visuals). `python3 scripts/gen_visuals.py --check` prints where the parts
sit in the robot frame if something looks off. Collisions stay boxes either way, so physics does not change.

## Useful stuff

```bash
ros2 launch sentry_sim sim.launch.py world:=test_arena start:=custom x:=0 y:=0   # simpler test room
ros2 launch sentry_sim sim.launch.py headless:=true rviz:=false                    # no window (for the AGX)
ros2 launch sentry_sim sim.launch.py with_odin1:=false                             # robot only, no lidar
ros2 launch sentry_sim sim.launch.py chase:=false                                  # normal Gazebo camera, no follow
ros2 launch sentry_sim sim.launch.py with_camera:=false                            # no robot camera (saves GPU)
ros2 launch sentry_sim sim.launch.py record:=true                                  # rosbag to ~/sentry_bags/<timestamp>
ros2 launch sentry_sim sim.launch.py enable_lidar:=false enable_camera:=true        # same as with_odin1 / with_camera
ros2 launch sentry_sim sim.launch.py physics_step:=0.002 real_time_factor:=2.0      # bigger step, twice real time
ros2 launch sentry_sim sim.launch.py control_rate:=200                              # swerve_controller at 200 Hz
ros2 launch sentry_sim sim.launch.py standalone:=false                              # no world/robot/RSP/RViz of its own
ros2 run sentry_sim demo_drive.py                                                  # scripted drive for the video
ros2 run sentry_sim diagnose.sh                                                    # if something looks broken
```

Lidar comes out on `/odin1/cloud_raw` (frame `lidar`), odom on `/robot/odometry`, drive commands go in on `/cmd_vel`. Frame names match `shanghai_sentry.yaml` in controls_odin1_nav.

The Odin1 sensor is its own file, `urdf/odin1.urdf.xacro`, so you can change its specs or swap it out without touching the robot.

Turning a sensor off (`with_odin1:=false`, `enable_lidar:=false`, `with_camera:=false`,
`enable_camera:=false`) leaves it out of the robot description, so Gazebo never creates the sensor and
nothing renders for it. `enable_lidar`, `enable_camera` and `enable_rviz` are aliases of `with_odin1`,
`with_camera` and `rviz`: `auto` follows the older argument, an explicit value wins, and neither
spelling carries its own default (`sentry_sim/components.py`).

### Camera

`with_camera:=true` adds the operator-view camera on the pitch link: the first-person view in the Gazebo
GUI (`V` in the teleop) and `/camera/image` + `/camera/camera_info` for bags. Its lens is three
arguments, `camera_hfov` (1.2 rad = 68.8 deg), `camera_width` (640) and `camera_height` (480); the
`<lens><intrinsics>` block in the URDF is computed from them, so the `K` matrix in `/camera/camera_info`
cannot drift from the rendered resolution.

This is deliberately **not** the auto-aim simulation's camera. That one is
`sentry_autoaim_sim/config/camera.yaml` at 79.2 deg, the FOV CV_Detection's solver uses, and it is what
the ground-truth detector, the metrics and the rendered auto-aim camera read. The two are kept separate
until the real Basler calibration is measured: changing this one would change every rendered
first-person view and every recorded bag.

### Rates

| Argument | What it changes |
|---|---|
| `physics_step` | the physics step in seconds (world default 0.001). A bigger step is cheaper and less accurate |
| `real_time_factor` | how fast simulated time runs against the wall clock: 1.0 real time, 2.0 twice as fast, 0 as fast as the machine manages. Timestamps and sensor rates are in simulated time, so they do not change |
| `control_rate` | how often `swerve_controller.py` turns `/cmd_vel` into module commands (100 Hz by default). Not physics |

`physics_step` and `real_time_factor` are applied together through the world's `set_physics` service
once Gazebo is up, so the value that was not asked for is sent as the world's own.

### Running inside another launch

`standalone:=false` says another launch owns the shared, one-per-machine pieces: the Gazebo world and
server, the robot spawn, `robot_state_publisher`, `/clock` in the bridge, RViz, the chase camera and
`kill_stale`. This run then starts only its own bridge, controller and odometry. Nothing spawns the
robot in that mode, so the caller must. The sensors and the GUI are unchanged either way. There is no
master launch in the tree yet; this prepares both simulation stacks for one.

## If it acts weird

Robot floating or looks like the old version: an old gazebo is probably still running.
```bash
pkill -f "gz sim"
```
then launch again.

More detail (every launch arg, physics, all the topics, tests, dimensions): `docs/DETAILS.md`
Walkthrough for showing it at a meeting: `docs/DEMO.md`

## Part 2 interface checks

`sim.launch.py` includes `gazebo_bridge.launch.py`, which loads
`config/gazebo_bridge.yaml`. Do not start a second bridge. The old
`config/bridge.yaml` is retained only for legacy callers.

From the **repository root on the Linux/AGX host**, with simulation running:

```bash
./scripts/run-sim.sh check
./scripts/run-sim.sh check-interfaces --mode stopped
```

The second command passively checks `/odin1/cloud_raw` as PointCloud2 and
`/robot/odometry` pose/twist. See the
[Part 2 acceptance procedure](../../../docs/simulation/ODIN1_SIM.md#part-2-bridge-and-acceptance)
for movement checks and remaining AGX validation.
