"""Scene constants with no Isaac Sim import, so the unit tests can read them."""
import math

# Floor top, from arc_arena.sdf. The Sentry frame origin is on the ground
# under the yaw axis and its wheels bottom out at z = 0 in that frame, so
# spawning the root 1 mm above the floor puts the wheels on it. A higher drop
# adds a contact impulse that yaws the robot before it settles.
FLOOR_TOP_Z = 0.012
SPAWN_CLEARANCE = 0.001

# Red Starting Zone centre, as START_POSES in sentry_sim/launch/sim.launch.py.
START_POSES = {
    'red': (-5.25, 0.0, 0.0),
    'blue': (5.25, 0.0, math.pi),
}

# One USD per arena subset; arc_isaac.assets.build_arena --subset writes them.
ARENA_FILES = {
    'full': 'arc_arena_2026.usda',
    'red_half': 'arc_arena_2026_red_half.usda',
}

# Camera mount in the pitch_link frame, from `pitch_to_camera` in
# sentry.urdf.xacro. At this mount the lens sits 0.01 m above the shooter box,
# which reaches 0.15 m further forward, so the shooter hides everything below
# about 4 degrees. That is faithful to the Gazebo model.
CAMERA_XYZ_URDF = (0.05, 0.0, 0.06)
