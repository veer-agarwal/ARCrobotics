# Showing the sim at a meeting

About 10 minutes. Have two terminals open with `source ~/arc/sentry_ws/install/setup.bash` done in both.

## 0. Before the meeting

- `pkill -f "gz sim"` so nothing stale is running
- `ros2 launch sentry_sim sim.launch.py` once to make sure it opens
- close it again, keep the terminals

## 1. Arena (1 min)

`ros2 launch sentry_sim sim.launch.py`

Say: 12 by 8 m like the ARCC 3v3 field. Start zones in the corners, capture point in the middle with
the bumpy road around it, high ground with ramps on each side, diagonal walls. Sizes that the rules
manual doesn't give are estimates and are all in `worlds/make_arena.py`.

## 2. Robot (1 min)

Zoom in on the robot in Gazebo. Say: dimensions are from the Onshape fit-check assembly through the
API, not eyeballed. 0.58 x 0.58 x 0.60 m, about 19.6 kg, centre of mass 19 cm up. Four swerve modules like the
real chassis, each a steer joint plus a driven wheel with M3508 / GM6020 torque and speed limits.
The light blue block on the left of the turret is the Odin1 adapter, at the calibrated position from
`shanghai_sentry.yaml`.

## 3. Driving (3 min)

Second terminal: `ros2 run sentry_sim wasd_teleop.py`

The Gazebo camera follows the robot from behind. Press V to cycle: chase -> first-person (a window
showing what the robot camera sees) -> free camera -> chase.

- W then let go: accelerates at 4 m/s^2, stops in about half a second
- A / D: spins in place (turn left / right)
- Q or E: watch the wheels turn 90 degrees first, then it strafes
- drive up the red high ground ramp, stop on top, strafe into the rail, it stays put
- drive across the bumpy road at normal speed, then Shift+W across it fast: it bounces
- drive into a wall: stops, wheels spin, nothing goes through

Say: none of this is scripted, it is all physics. The controller only turns `/cmd_vel` into steer
angles and wheel speeds, with a 20 ms command latency like the real serial link.

## 4. Gimbal (30 s)

R and F tilt the shooter up and down. C recentres. Limits are 25 deg up / 28 deg down, straight from PITCH_MAX_ANGLE / PITCH_MIN_ANGLE in the Type C firmware (robot_sentry.h).

## 5. Odin1 (1 min)

Point at RViz. Say: the dots are the simulated Odin1, 120 x 90 degree FOV, 0.5 degree resolution,
15 Hz, 0.2 to 30 m, 3 cm noise, all from the datasheet. It's on `/odin1/cloud_raw` in the `lidar`
frame, which is what the nav stack subscribes to. The sensor is its own xacro file so Kaylie can
tune it without touching the robot.

## 6. Other drivetrains (1 min)

Ctrl+C the launch, then:

`ros2 launch sentry_sim sim.launch.py drive:=xdrive`

Drive it with WASD again (A/D turn, Q/E strafe). Then `drive:=mecanum`. Say: same arena, same controls, same controller;
only the wheel module changes. For the future robots.

## 7. If someone asks

- "Does it run on the AGX?" `headless:=true rviz:=false`, no window needed. (Say whether it has been tried yet.)
- "How do we hook up nav?" Part 2 topic names match; the simulation TF and ramp behavior still need a Nav2 integration step.
- "How do we know the physics is right?" `test/pybullet_drive_test.py` runs 29 scenarios (ramps, rails, bumpy road, wall, tip-over on a 30 degree slope, pitch hold, wheel slip) and `test/check_model.py` runs 158 static checks. Both run without Gazebo.
- "What's not realistic?" No suspension, no motor torque-speed curve, chassis and turret are one rigid body, collisions are boxes even when the CAD meshes are drawn, the lidar sees its own barrel. All listed in `docs/DETAILS.md`.
