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
ros2 run sentry_sim demo_drive.py                                                  # scripted drive for the video
ros2 run sentry_sim diagnose.sh                                                    # if something looks broken
```

Lidar comes out on `/odin1/cloud_raw` (frame `lidar`), odom on `/robot/odometry`, drive commands go in on `/cmd_vel`. Frame names match `shanghai_sentry.yaml` in controls_odin1_nav.

The Odin1 sensor is its own file, `urdf/odin1.urdf.xacro`, so you can change its specs or swap it out without touching the robot.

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
