# sentry_sim

## What this is

Gazebo Harmonic (gz-sim 8, DART) simulation of the NYU ARC Sentry with a simulated Manifold Odin1
LiDAR + IMU, for ROS 2 Humble on Ubuntu 22.04. The same package runs on the Jetson AGX Orin
(headless). It exists so `controls_odin1_nav` (Nav2) and the gimbal code can be exercised without
the robot: the chassis is four physically simulated swerve modules driven by a `/cmd_vel` to
per-module controller with the real motor limits, the gimbal pitch is a force-mode PID joint, and
the Odin1 publishes a 240 x 180 point cloud at 15 Hz in the `lidar` frame plus a 200 Hz IMU.
Masses, dimensions and sensor mount come from the team Onshape CAD and
`shanghai_sentry.yaml`.

## Layout

```
sentry_sim/
  urdf/sentry.urdf.xacro          robot: chassis block + turret + pitch joint + 4 wheel modules (swerve | mecanum | xdrive) (+ Odin1, + camera)
  urdf/sentry_dims.xacro          every dimension, mass, motor limit and PID gain (from the CAD). Edit numbers here.
  urdf/odin1.urdf.xacro           Odin1 macro: box body, `lidar` + `imu` frames, gpu_lidar + imu sensors
  urdf/sentry_visuals.xacro       GENERATED (scripts/gen_visuals.py): CAD part visuals for turret_link / pitch_link
  meshes/wheels/                  procedural drivetrain meshes (scripts/gen_wheel_meshes.py)
  meshes/cad/                     Onshape CAD export: manifest.json + parts/*.stl|glb (scripts/import_cad_meshes.py)
  scripts/import_cad_meshes.py    unpack sentry_cad_meshes*.zip into meshes/cad/, optional glb -> STL, run gen_visuals
  scripts/gen_visuals.py          manifest -> urdf/sentry_visuals.xacro (--check: robot-frame bboxes; --selftest)
  scripts/gen_wheel_meshes.py     procedural swerve / mecanum / omni wheel STLs -> meshes/wheels/ (needs trimesh)
  scripts/build_model.py          xacro -> URDF -> `gz sdf -p` SDF, body-frame fdir1 for mecanum (used by the launch)
  scripts/chase_cam.py            Gazebo GUI camera modes: third-person follow / first-person (rqt) / free (V in teleop)
  worlds/arc_arena.sdf            12 x 8 m ARC 3v3-style field (ramps + railed high ground, bumpy road)
  worlds/test_arena.sdf           simple rectangular room with ramps and boxes
  worlds/make_arena.py            generates arc_arena.sdf (edit + rerun instead of hand-editing the sdf)
  launch/gazebo_bridge.launch.py  Dedicated Part 2 bridge startup
  config/gazebo_bridge.yaml       Gazebo <-> ROS topic map (ros_gz_bridge)
  launch/sim.launch.py            one-command launch: gz server (+gui), spawn, bridge, controllers, RViz
  rviz/sentry.rviz                RViz: TF, robot model, Odin1 cloud, /robot/odometry (green) vs /wheel_odom (red)
  sentry_sim/swerve_kinematics.py shared pure-python swerve IK / FK / steer selection (no ROS)
  scripts/swerve_controller.py    /cmd_vel -> 4 steer rates + 4 wheel speeds, speed/accel/steer limits, latency
  scripts/wheel_odometry.py       /joint_states -> /wheel_odom (FK), /odom_error vs ground truth
  scripts/wasd_teleop.py          keyboard teleop (WASD/QE/RF), hold or latch mode
  scripts/demo_drive.py           scripted drive for the video (--section name|all)
  scripts/diagnose.sh             versions, stale processes, model expansion, live gz + ROS checks
  test/check_model.py             static URDF / bridge / world / kinematics consistency check (no Gazebo)
  test/pybullet_drive_test.py     physics regression test in PyBullet (no Gazebo)
```

## Install

```bash
sudo apt install ros-humble-ros-gzharmonic ros-humble-xacro ros-humble-robot-state-publisher \
                 ros-humble-rviz2 ros-humble-tf2-tools ros-humble-rqt-image-view
sudo apt install ros-humble-foxglove-bridge      # optional, foxglove:=true
pip install pybullet xacro                       # only for the offline tests
pip install trimesh                              # only for import_cad_meshes.py --to-stl / gen_wheel_meshes.py

mkdir -p ~/arc/sentry_ws/src && cd ~/arc/sentry_ws/src
# put this folder here (git clone, or copy sentry_sim/)
cd ~/arc/sentry_ws && colcon build --symlink-install && source install/setup.bash
```

`--symlink-install` matters: xacro, worlds, launch and scripts are then read from `src/`, so an edit
does not need a rebuild. Without it, an old model keeps loading until you `colcon build` again.

## Run

```bash
ros2 launch sentry_sim sim.launch.py                                   # arc_arena, red start, GUI + RViz
ros2 launch sentry_sim sim.launch.py start:=blue
ros2 launch sentry_sim sim.launch.py world:=test_arena start:=custom x:=0 y:=0 yaw:=0
ros2 launch sentry_sim sim.launch.py with_odin1:=false rviz:=false      # robot only, no sensors
ros2 launch sentry_sim sim.launch.py headless:=true                     # AGX Orin: server only, no GUI, no RViz
ros2 launch sentry_sim sim.launch.py headless:=true record:=true bag_dir:=/data/bags/run1
ros2 launch sentry_sim sim.launch.py with_camera:=true foxglove:=true
```

| arg | default | meaning |
|---|---|---|
| `world` | `arc_arena` | `arc_arena` or `test_arena` (worlds/<name>.sdf) |
| `drive` | `swerve` | `swerve`, `mecanum` or `xdrive`; passed to the xacro, `swerve_controller`, `wheel_odometry` (and `build_model.py` for the non-swerve SDF). See Drivetrains |
| `start` | `red` | `red`, `blue` or `custom` (custom uses `x y yaw`) |
| `x`, `y`, `yaw` | red start pose | spawn pose (m, m, rad) when `start:=custom` |
| `headless` | `false` | gz server only with headless rendering; implies `gui:=false rviz:=false` |
| `gui` | `!headless` | run the Gazebo GUI |
| `rviz` | `true` | run rviz2 with `rviz/sentry.rviz` |
| `with_odin1` | `true` | include the simulated Odin1 (lidar + imu) |
| `with_camera` | `auto` | add a 640 x 480 RGB camera on the pitch link (`/camera/image`); `auto` = on when the GUI runs, off when headless / `gui:=false`; `true` / `false` force it |
| `record` | `false` | `ros2 bag record` the contract topics |
| `bag_dir` | timestamped dir | bag output directory |
| `kill_stale` | `true` | `pkill` leftover `gz sim` / `parameter_bridge` before starting |
| `chase` | `true` | start in the third-person chase camera in the Gazebo GUI (`scripts/chase_cam.py`, uses the GUI `/gui/follow` services; offset -2.5 m behind, 1.2 m up in the robot frame). `V` in the teleop cycles third -> first -> free (see below) |
| `foxglove` | `false` | run `foxglove_bridge` (port 8765) for a browser dashboard |
| `cad_visuals` | `auto` | `auto` (CAD meshes iff `<share>/meshes/cad/manifest.json` exists), `true` or `false` (box model). See Realistic robot model |

On the AGX Orin use `headless:=true`; the point cloud still renders through ogre2 (EGL). If the
real-time factor drops below 1, set `max_step_size` to 0.002 in the world file.

## Drivetrains

`drive:=swerve|mecanum|xdrive` (launch arg, default swerve). All three share the chassis, turret, pitch
joint and Odin1; only the wheel modules change.

| drive | wheels | how it moves in sim |
|---|---|---|
| swerve | 4 steer + drive modules (the real Sentry) | steer joints turn, then wheels drive; all from physics |
| mecanum | 4 fixed wheels, 45 deg rollers | anisotropic tyre friction: free along the roller direction, grip across it. The roller direction is fixed in the body frame, so the model is spawned as SDF produced by `scripts/build_model.py` (`gz sdf -p` + `gz:expressed_in="base_footprint"` on each `fdir1`). Needs `gz` on PATH; the launch falls back to the URDF with a warning otherwise |
| xdrive | 4 omni wheels at the corners, axles pointing at the centre | anisotropic friction with the free direction along the axle, which does not rotate with the wheel, so the plain URDF works |

Kinematics for all three live in `sentry_sim/swerve_kinematics.py` (`module_targets` for swerve,
`fixed_wheel_targets` / `fixed_wheel_fk` for the other two). `swerve_controller.py` and
`wheel_odometry.py` take the same `drive` parameter. Wheel torque and speed limits are shared.

## Teleop

Second terminal, `source install/setup.bash` first:

```bash
ros2 run sentry_sim wasd_teleop.py                         # hold mode (default)
ros2 run sentry_sim wasd_teleop.py --ros-args -p mode:=latch
ros2 run sentry_sim wasd_teleop.py --ros-args -p linear_speed:=1.5 -p yaw_rate:=2.0
```

| key | action |
|---|---|
| `W` / `S` | forward / back |
| `A` / `D` | turn (yaw) left / right (whole body turns) |
| `Q` / `E` | strafe left / right |
| `R` / `F` | gimbal pitch up / down |
| `Shift` + key | boost (x `boost_factor`, default 2) |
| `Space` | stop everything (zero twist, hold pitch, clear latches) |
| `T` / `G` | speed + / - |
| `C` | center gimbal (pitch 0) |
| `V` | cycle the Gazebo camera: third-person chase -> first-person -> free (`scripts/chase_cam.py --cycle`) |
| `Esc` | quit (publishes a zero twist first) |

Camera modes (`scripts/chase_cam.py`, state in `/tmp/sentry_chase_cam`: mode name, plus the rqt PID in first mode):

| mode | what it does |
|---|---|
| `third` | GUI follows `sentry` at offset (-2.5, 0, 1.2) m in the robot frame (`/gui/follow` + `/gui/follow/offset`). Default at launch |
| `first` | follow off, then `ros2 run rqt_image_view rqt_image_view /camera/image` is opened as a detached child (a first-person window from the robot camera). Leaving the mode kills it. Needs the camera, hence `with_camera` defaults to on with the GUI |
| `free` | follow off, no window |

`chase_cam.py --mode third|first|free`, `--cycle`, `--toggle` (third <-> free) and `--off` all work from a shell.
`--gz-track` makes first mode try the gz-sim 8 `/gui/track` service (`gz.msgs.CameraTrack`, FOLLOW_LOOK_AT
from a point on the turret) before falling back to rqt; the message fields are unverified so it is off by default.

Modes: in **hold** mode a movement key is active while it keeps arriving through keyboard
autorepeat and is released `key_timeout` (0.5 s) after the last repeat, so the robot stops when you
let go. In **latch** mode a key press toggles that movement on and off (for SSH sessions without
autorepeat); `Space` clears everything. Hold mode feels smoother with a faster autorepeat:
`xset r rate 200 30`.

Gimbal pitch by hand (radians, URDF convention: positive = nose down, range -0.4363 .. 0.4887):

```bash
ros2 topic pub -1 /gimbal/pitch_cmd std_msgs/msg/Float64 "{data: -0.3}"   # 17 deg up
ros2 topic pub -1 /gimbal/pitch_cmd std_msgs/msg/Float64 "{data: 0.0}"
```

## Demo drive for the video

`demo_drive.py` publishes `/cmd_vel` and `/gimbal/pitch_cmd` at 20 Hz and closes the loop on
`/robot/odometry` for the `goto` section:

```bash
ros2 run sentry_sim demo_drive.py                              # all sections in order
ros2 run sentry_sim demo_drive.py --section forward,spin,gimbal --speed 1.5
ros2 run sentry_sim demo_drive.py --section goto              # up the red high-ground west ramp and back
```

Sections: `settle`, `forward`, `backward`, `strafe_left`, `strafe_right`, `spin`, `figure8`,
`gimbal`, `goto`, `stop`. It always finishes with a zero twist, also on Ctrl-C. Add `record:=true`
to the launch to bag the run.

## Topics and frames

| ROS topic | type | direction | notes |
|---|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | ROS only | body frame: linear.x forward, linear.y left, angular.z yaw. Consumed by `swerve_controller` only, not bridged |
| `/swerve/<m>/steer_vel` | std_msgs/Float64 | ROS -> GZ | steer joint rate, rad/s, `m` in fl fr rl rr (JointController velocity mode; swerve only) |
| `/swerve/<m>/wheel` | std_msgs/Float64 | ROS -> GZ | wheel angular velocity, rad/s |
| `/gimbal/pitch_cmd` | std_msgs/Float64 | ROS -> GZ | pitch target, rad; publishers clamp to [-0.4363, 0.4887] |
| `/joint_states` | sensor_msgs/JointState | GZ -> ROS | 4 steer (swerve only) + 4 wheel + pitch, ~100 Hz |
| `/robot/odometry` | nav_msgs/Odometry | GZ -> ROS | ground truth, frame `odom`, child `base_footprint`, 50 Hz |
| `/tf` | tf2_msgs/TFMessage | GZ -> ROS | `odom -> base_footprint`; the rest comes from robot_state_publisher |
| `/wheel_odom` | nav_msgs/Odometry | ROS only | forward kinematics from `/joint_states` (`wheel_odometry.py`, per drivetrain) |
| `/odom_error` | std_msgs/Float64 | ROS only | planar distance `/wheel_odom` vs `/robot/odometry`, m |
| `/swerve/state` | std_msgs/Float64MultiArray | ROS only | [steer fl fr rl rr, wheel target fl..rr, wheel actual fl..rr] |
| `/odin1/cloud_raw` | sensor_msgs/PointCloud2 | GZ -> ROS | frame `lidar`, 240 x 180, 15 Hz (gz topic `/odin1/lidar/points`) |
| `/odin1/imu` | sensor_msgs/Imu | GZ -> ROS | frame `imu`, 200 Hz |
| `/camera/image`, `/camera/camera_info` | Image, CameraInfo | GZ -> ROS | only when the camera is on (`with_camera`: auto = with the GUI) |
| `/clock` | rosgraph_msgs/Clock | GZ -> ROS | main launched ROS nodes use `use_sim_time` |

Frames: `odom -> base_footprint -> turret_link -> pitch_link` and
`turret_link -> odin1_link -> lidar, imu`, matching
`controls_odin1_nav/config/deployments/shanghai_sentry.yaml`. The robot frame origin is on the
ground under the yaw axis, +X forward, +Y left, +Z up. The chassis is not a separate rotating body:
the real Sentry does not track chassis yaw, so `turret_link` is the rigid body and carries the
chassis geometry; the four steer modules rotate under it.

## Nav2 hookup

The Part 2 topics are available with simulation time. The hardware navigation
stack does not yet run unchanged against this simulation:

- point cloud on `/odin1/cloud_raw`, frame `lidar` (same frame name and mount pose as the deployment yaml)
- odometry on `/robot/odometry` (frame `odom`, child `base_footprint`) from Gazebo ground truth, which stands
  in for the Odin1 onboard odometry the real stack consumes
- `/wheel_odom` is the swerve dead-reckoning estimate for comparison; `/odom_error` shows how far it
  drifts (centimetres over a lap, more after wheel slip on ramps and bumps)
- `odom -> base_footprint` TF comes from Gazebo, the static tree from `robot_state_publisher`

The simulation image does not include Nav2 or the project mapping filters.
Its `base_footprint` tilts on ramps, and its TF tree differs from the hardware
Odin pipeline. Resolve these differences before adding navigation.
See the [Part 2 acceptance procedure](../../../../docs/simulation/ODIN1_SIM.md#part-2-bridge-and-acceptance).

## Physics and actuator model

What is physically simulated and roughly right:

- masses and CoM from the CAD (total about 19.6 kg, CoM 0.19 to 0.22 m up), chassis + turret as one
  rigid body, 1.5 kg pitch body, 0.7 kg per swerve module
- four real swerve modules: continuous steer joint about Z and a driven wheel about Y at each
  corner, so gravity, ramps, walls, rails and acceleration all come from the physics engine
- motor limits: M3508 (19:1) wheels capped at 50 rad/s and 4 N*m, GM6020 steer at 12 rad/s,
  150 rad/s^2 and 2 N*m, pitch motor 3 N*m; robot limits 3.0 m/s, 6 rad/s, 4 m/s^2, 12 rad/s^2
  enforced by `swerve_controller`
- tyre friction mu 1.0 with small DART slip compliance, so the wheels can scrub sideways while
  re-steering and creep under drive torque; pushing a wall is bounded by motor torque and friction
- 100 Hz control loop with 20 ms command latency, 0.3 rad/s wheel deadband, wheel speed scaled by
  cos(steer error) while a module re-steers, 0.5 s command timeout to zero (`control_rate:=<Hz>`
  changes the loop rate; the physics step is `physics_step` and the speed of simulated time against
  the wall clock is `real_time_factor`)
- pitch joint: force-mode PID (Kp 15, Ki 2, Kd 1, output clamped to 3 N*m) holding against gravity,
  limits 25 deg up / 28 deg down (Type C firmware)

What is not modelled:

- no suspension (rigid modules, so bumps go straight into the body)
- no motor torque-speed curve, no back-EMF: full torque is available at every speed up to the cap
- no gear backlash, no steer angle sensor noise
- chassis and turret are one rigid body (no yaw joint, no chassis yaw tracking)
- the lidar sees the robot's own barrel and Odin1 adapter when the gimbal is pointed into its field
  of view, as on the real robot
- collisions are boxes and cylinders (visuals can be the CAD and wheel meshes; physics does not see them)

## Diagnostics

```bash
ros2 run sentry_sim diagnose.sh          # versions, stale processes, env, xacro expansion, live gz + ROS checks
ros2 run sentry_sim diagnose.sh --kill   # also kill stale gz sim / bridge / rsp / swerve_controller
```

The most common failure mode is a stale Gazebo server: a previous `gz sim` (or bridge) is still
running, so the new launch attaches to the old world and you see the robot float, an old model
appear, or topics with no data. The launch runs `kill_stale:=true` by default; if you disabled it
or something survived, run `pkill -f "gz sim"` (and `pkill -f parameter_bridge`) and relaunch. If
edits to the xacro or world do not show up, the workspace was built without `--symlink-install`:
rebuild, or use `colcon build --symlink-install` once.

## Tests

```bash
python3 src/sentry_sim/test/check_model.py [--verbose]           # xacro + xmllint only; `gz sdf -p` if gz is on PATH
python3 src/sentry_sim/test/pybullet_drive_test.py [--verbose] [--gui]   # pip install pybullet xacro
ros2 run sentry_sim wasd_teleop.py --selftest                     # key handling logic, no tty / ROS needed
```

`check_model.py` renders the URDF (default, `with_odin1:=false`, `with_camera:=true`) and checks
inertials, total mass and CoM, wheel placement, joint axes and limits, expected links and frames,
the Gazebo systems and their topics against `config/gazebo_bridge.yaml` (`/cmd_vel` must not be
bridged), the world plugins and physics engine, the joint names used by the controller, and runs
unit tests on `swerve_kinematics.py` (IK, FK round trip, steer flip selection, steer gain).

`pybullet_drive_test.py` loads the same URDF in PyBullet, drives it with the real kinematics module
and the controller's ramp limits, and asserts on: settle, forward, strafe, yaw rate, 2.5 m/s and hard
reverse, steer response (0 to 90 deg in under 0.35 s), 15 and 20 deg ramps up and down, strafing
into a rail, a 30 deg static incline on the brakes, the bumpy road at 1 and 2.5 m/s, a wall hit at
1.5 m/s, pitch hold at both limits, and wheel slip during a full-throttle launch. PyBullet is not
DART, so it guards the URDF, kinematics and mass sanity rather than predicting exact Gazebo
numbers. Run both after changing anything in `sentry_dims.xacro`, the controller or the bridge.

## Manual Gazebo checklist

1. `ros2 launch sentry_sim sim.launch.py`: the robot rests on 4 wheels, no bounce, no sinking.
2. `ros2 topic echo /robot/odometry --field twist.twist` is about 0 at rest.
3. `ros2 topic hz /odin1/cloud_raw` is about 15 Hz; `ros2 topic echo /odin1/cloud_raw --no-arr | head`
   shows `frame_id: lidar`, width 240, height 180.
4. `ros2 run tf2_tools view_frames`: `odom -> base_footprint -> turret_link -> pitch_link`,
   `turret_link -> odin1_link -> lidar, imu`.
5. WASD: W drives forward, A turns left (counter-clockwise), Q strafes left, R tilts the gimbal up.
   Releasing a key stops the robot within about 0.5 s. Strafing from rest re-steers the modules first.
6. Drive up a ramp onto the high ground, into a rail (blocked, no tipping), over the bumpy road at
   1 m/s (crosses) and into a wall at speed (stops, no flip).
7. `ros2 topic echo /odom_error` grows to centimetre level while driving and jumps after wheel
   slip on the bumpy road.
8. `headless:=true` gives the same topic rates as with the GUI.

## Known simplifications

- Collisions are boxes and cylinders (visuals can be the CAD meshes, see below). No suspension.
- Chassis + turret are one rigid body; the chassis does not rotate under the turret.
- Bumpy-road pipe size (3 cm), high-ground size, ramp angles and rail height in `arc_arena.sdf` are
  estimates; the ARCC 2026 Events Manual only gives the 12 x 8 m field size. Rails run along every
  non-ramp edge of the raised areas because a 20 cm free drop will nose-plant and flip a robot of this
  geometry, in sim and in reality.
- Joint effort limits (4 N*m wheel, 2 N*m steer, 3 N*m pitch) are in the URDF; DART applies them to
  the velocity and position commands, so wall pushes and bump climbing are bounded by motor torque
  and tyre friction rather than being kinematic.
- Pitch limits (25 deg up, 28 deg down) come from the Type C firmware software limits (robot_sentry.h); the physical hard stops may differ slightly.

## Robot model (from CAD, 2026-09-25)

Robot frame: origin on the ground under the yaw axis, +X forward, +Y left, +Z up.

| part | value |
|---|---|
| envelope | 0.58 x 0.58 x 0.60 m (nav footprint radius 0.41 m = the diagonal) |
| chassis frame | 0.52 x 0.52 m, z 0.11..0.28 |
| wheels | 4, r 0.065 m, at (±0.18, ±0.18) |
| yaw ring | r 0.155 m, z 0.27..0.38 |
| turret side posts | x -0.10..0.06, y ±0.072, z 0.21..0.51 |
| pitch axis | along Y through (0, *, 0.482) |
| pitch limits | 28 deg down .. 25 deg up (Type C firmware `PITCH_MIN_ANGLE` / `PITCH_MAX_ANGLE`, robot_sentry.h) |
| Odin1 (IMU datum) | (0.0123, 0.1636, 0.5099) on turret_link, from shanghai_sentry.yaml |

The Odin1 adapter bolts to the left turret side post (the yaw frame). It turns with yaw and
does **not** move with pitch.

## Realistic robot model (CAD meshes)

`launch cad_visuals:=auto|true|false` (default auto). With the meshes present, turret_link and pitch_link draw
the real Onshape parts; otherwise (or with `false`) the box/cylinder visuals in `sentry.urdf.xacro` are used.
Collisions, inertials, joints and plugins are identical in both cases, so nothing physical changes.

Workflow:

1. Export from Onshape through its API: `sentry_cad_meshes.zip` = `manifest.json` + `parts/pNNN.glb`
   (binary glTF, metres, each part in its own part-studio frame; one file per unique part, reused by every
   occurrence of that part).
2. `python3 scripts/import_cad_meshes.py [--zip PATH] [--to-stl] [--decimate 0.5]`: wipes `meshes/cad/`,
   unpacks the zip there, optionally converts every glb to binary STL with `trimesh` (rewriting the manifest
   `file` fields; decimation is skipped silently when `fast_simplification` is missing), then runs
   `scripts/gen_visuals.py`, which writes `urdf/sentry_visuals.xacro`. Without a manifest it writes a stub
   with empty macros, so the include in `sentry.urdf.xacro` is always valid.
3. `colcon build` (or `--symlink-install`) so `share/sentry_sim/meshes/cad/` exists; the launch resolves
   `auto` to true iff `<share>/meshes/cad/manifest.json` exists (xacro cannot stat files) and passes
   `cad_visuals:=true|false` to the xacro, which only understands those two values.

Frame math (`gen_visuals.py`): the manifest gives, per occurrence, `transform` T (row-major 4x4, part frame to
CAD assembly frame) and `frames.cad_to_robot_translation` c (robot = CAD + c, no rotation). The robot origin is
turret_link's origin; pitch_link's origin is `frames.pitch_link_origin_robot` = (0, 0, 0.482) with identity
rotation at pitch 0. So a visual in link L has

    xyz = T[0:3, 3] + c - origin_L          (origin_L = 0 for turret_link, (0, 0, 0.482) for pitch_link)
    rpy = fixed-axis roll/pitch/yaw of T[0:3, 0:3]   (URDF: R = Rz(yaw) Ry(pitch) Rx(roll), atan2 extraction with
                                                      the gimbal-lock guard; round trip self-tested to 1e-9)

Example: translation (0.1, -0.5, 0.3) with c = (0.017, 0.482, 0.208) gives xyz (0.117, -0.018, 0.508) on
turret_link and (0.117, -0.018, 0.026) on pitch_link. `gen_visuals.py --check` prints the per-link bounding box
in the robot frame (expect turret roughly x,y -0.3..0.3, z 0..0.6; pitch parts around z 0.44..0.55).

Visuals are emitted as the xacro macros `cad_visuals_turret` / `cad_visuals_pitch` (a URDF `<visual>` must sit
inside its `<link>`, so the link calls the macro) with `<mesh filename="package://sentry_sim/meshes/cad/...">`.
Gazebo resolves `package://` through `GZ_SIM_RESOURCE_PATH`, which the launch extends with the parent of the
share dir (it looks for `sentry_sim/meshes/...` under each entry); RViz resolves it through the ament index.
Both load STL and glb, but STL is the safer default (every Gazebo / RViz / assimp build reads binary STL; glTF
support depends on the assimp version), hence `--to-stl`. Mecanum / xdrive spawn the SDF from
`scripts/build_model.py`; the launch forwards `cad_visuals` to it (`--cad-visuals`), so that SDF carries the same
visuals as the URDF (`gz sdf -p` keeps the `package://` URIs).

## Odin1 (for the sensor side)

`urdf/odin1.urdf.xacro` is self-contained. To use it on any robot:

```xml
<xacro:include filename="$(find sentry_sim)/urdf/odin1.urdf.xacro"/>
<xacro:odin1 parent="turret_link" xyz="0.0123 0.1636 0.5099" rpy="0 0 0"/>
```

Every spec is a macro parameter with the datasheet value as default:
`hfov_deg=120 vfov_deg=90 ang_res_deg=0.5 min_range=0.20 max_range=30 update_rate=15
range_noise_stddev=0.03`. The `lidar` frame can be offset from the IMU datum with
`lidar_xyz` / `lidar_rpy` once the IMU-to-optical offset is known. The gz topic prefix is
`odin1/lidar` (point cloud on `odin1/lidar/points`) and `odin1/imu`, bridged to `/odin1/cloud_raw`
and `/odin1/imu`. The world must load `gz::sim::systems::Sensors` (both worlds here do).
