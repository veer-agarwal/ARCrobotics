"""Phase 1 entry point: one Sentry in the 2026 arena.

Run on the workstation, from any directory:

    ./run.sh
    ./run.sh --headless --steps 800

`run.sh` finds Isaac Sim and calls this file with its bundled Python.

This runs from the committed assets alone. It does not need a
controls_odin1_nav checkout, with one exception: `--drive demo` imports the
swerve kinematics from there, and holds the robot still if it is missing.

The ROS interface in arc_isaac/ros/contract.py is not wired up yet. Until it
is, `--drive demo` moves the chassis with the in-process swerve controller so
the physics can be checked without ROS.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..')))


def parse_args():
    parser = argparse.ArgumentParser(description='One Sentry in the ARC 2026 arena.')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--steps', type=int, default=0,
                        help='stop after N render steps (0 = until closed)')
    parser.add_argument('--subset', default='full', choices=('full', 'red_half'))
    parser.add_argument('--start', default='red', choices=('red', 'blue'))
    parser.add_argument('--drive', default='demo', choices=('demo', 'still'),
                        help='demo: scripted square through the in-process '
                             'swerve controller; still: no command')
    parser.add_argument('--pitch-deg', type=float, default=0.0,
                        help='gimbal pitch hold; positive is nose DOWN')
    parser.add_argument('--camera-xyz', default=None, metavar='X,Y,Z',
                        help='camera mount in pitch_link; default is the '
                             'Gazebo mount')
    parser.add_argument('--save-frame', default=None,
                        help='write one camera PNG to this path and exit')
    return parser.parse_args()


ARGS = parse_args()

# Isaac Sim boots here. Nothing from omni or pxr may be imported above.
from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({
    'headless': ARGS.headless,
    'renderer': 'RaytracedLighting',
})

import numpy as np  # noqa: E402
from isaacsim.core.api import SimulationContext  # noqa: E402

from arc_isaac import params, paths, scene  # noqa: E402
from arc_isaac.ros.contract import MODULES  # noqa: E402

PHYSICS_DT = 1.0 / 120.0
RENDER_DT = 1.0 / 60.0
CAMERA_RESOLUTION = (640, 480)


class SquareDemo:
    """Forward, left, back, right, then spin, inside open ground.

    The long barrier's near face is at x = -3.75; with the 0.58 m armor
    envelope the Sentry stops at x = -4.040, 1.21 m ahead of the Red spawn,
    so the forward leg is 0.8 m. Lateral travel at x = -5.25 is open.
    """
    SPEED = 0.8
    LEGS = (
        (1.0, (SPEED, 0.0, 0.0)), (0.5, (0.0, 0.0, 0.0)),
        (2.5, (0.0, SPEED, 0.0)), (0.5, (0.0, 0.0, 0.0)),
        (1.0, (-SPEED, 0.0, 0.0)), (0.5, (0.0, 0.0, 0.0)),
        (2.5, (0.0, -SPEED, 0.0)), (0.5, (0.0, 0.0, 0.0)),
        (3.0, (0.0, 0.0, 1.0)), (0.5, (0.0, 0.0, 0.0)),
    )
    TOTAL = sum(duration for duration, _ in LEGS)

    def command(self, t):
        phase = t % self.TOTAL
        for duration, cmd in self.LEGS:
            if phase < duration:
                return cmd
            phase -= duration
        return (0.0, 0.0, 0.0)


def load_demo_chassis(dims):
    """The in-process swerve controller, or None when it cannot be loaded.

    It imports sentry_sim.swerve_kinematics from controls_odin1_nav rather
    than carrying a copy, so it is the one part of a run that needs that
    checkout. Everything else runs from the committed assets.
    """
    try:
        paths.add_gazebo_packages_to_path()
        from arc_isaac.control.swerve_inprocess import SwerveChassis
    except (RuntimeError, ImportError) as error:
        print(f'demo drive unavailable, holding still: {error}')
        return None
    return SwerveChassis(dims)


def main():
    config = params.load()
    dims, derived, camera = config['dims'], config['derived'], config['camera']

    stage = scene.build_stage(ARGS.subset)
    sentry_path = scene.add_sentry(stage, ARGS.start)
    mount = tuple(camera['mount_xyz'])
    if ARGS.camera_xyz:
        mount = tuple(float(v) for v in ARGS.camera_xyz.split(','))
        if len(mount) != 3:
            raise SystemExit('--camera-xyz needs three numbers: X,Y,Z')
    camera_path = scene.attach_camera(stage, sentry_path, camera, mount)

    context = SimulationContext(physics_dt=PHYSICS_DT, rendering_dt=RENDER_DT,
                                stage_units_in_meters=1.0)
    context.initialize_physics()

    # Articulation views are only valid after physics starts.
    from isaacsim.core.prims import Articulation
    sentry = Articulation(f'{sentry_path}/base_footprint', name='sentry')
    sentry.initialize()

    dof = list(sentry.dof_names)
    steer_idx = [dof.index(f'{m}_steer_joint') for m in MODULES]
    wheel_idx = [dof.index(f'{m}_wheel_joint') for m in MODULES]
    pitch_idx = dof.index('pitch_joint')
    pitch_target = max(derived['pitch_lower'],
                       min(derived['pitch_upper'], math.radians(ARGS.pitch_deg)))

    chassis = load_demo_chassis(dims) if ARGS.drive == 'demo' else None
    demo = SquareDemo()

    start = scene.START_POSES[ARGS.start]
    print('--- ARC 2026 Isaac Sim: Phase 1 Sentry ---')
    print(f'arena     {ARGS.subset}')
    print(f'sentry    start {ARGS.start} ({start[0]}, {start[1]}) '
          f'yaw {math.degrees(start[2]):.0f} deg, {len(dof)} DOF')
    print(f'camera    {camera["width"]}x{camera["height"]}, hfov '
          f'{math.degrees(camera["hfov_rad"]):.1f} deg, fx {camera["fx"]:.1f}, '
          f'mount {mount}')
    print(f'drive     {"scripted square (in-process)" if chassis else "still"}')
    print(f'physics   {1.0 / PHYSICS_DT:.0f} Hz, render {1.0 / RENDER_DT:.0f} Hz')
    print('---')

    annotator = None
    if ARGS.save_frame:
        import omni.replicator.core as rep
        product = rep.create.render_product(camera_path, CAMERA_RESOLUTION)
        annotator = rep.AnnotatorRegistry.get_annotator('rgb')
        annotator.attach([product])

    step = 0
    settle_reported = False
    while simulation_app.is_running():
        # The simulation clock is the authority, not the loop counter:
        # step(render=True) advances by rendering_dt, which is several physics
        # substeps, so step * PHYSICS_DT would undercount elapsed time.
        t = context.current_time

        # Zero rate targets hold the modules and wheels still.
        velocities = np.zeros((1, len(dof)), dtype=np.float32)
        if chassis is not None:
            positions = sentry.get_joint_positions()[0]
            steer_angles = {m: float(positions[i])
                            for m, i in zip(MODULES, steer_idx)}
            steer_rates, wheel_rates = chassis.targets(*demo.command(t),
                                                       steer_angles)
            for m, i in zip(MODULES, steer_idx):
                velocities[0, i] = steer_rates[m]
            for m, i in zip(MODULES, wheel_idx):
                velocities[0, i] = wheel_rates[m]
        sentry.set_joint_velocity_targets(velocities)
        # With joint_indices the value array is shaped to the indices.
        sentry.set_joint_position_targets(
            np.full((1, 1), pitch_target, dtype=np.float32),
            joint_indices=np.array([pitch_idx]))

        context.step(render=True)
        step += 1
        now = context.current_time

        if not settle_reported and now >= 2.0:
            settle_reported = True
            z = float(sentry.get_world_poses()[0][0][2])
            print(f'settled by t=2 s at z = {z:.4f} m '
                  f'(floor top is {scene.FLOOR_TOP_Z})')
        if step % 200 == 0:
            pose = sentry.get_world_poses()[0][0]
            print(f't={now:6.1f}s  sentry ({pose[0]:6.2f}, {pose[1]:6.2f}, '
                  f'{pose[2]:5.3f})')
        if annotator is not None and step == 150:
            from PIL import Image
            frame = annotator.get_data()
            data = frame['data'] if isinstance(frame, dict) else frame
            Image.fromarray(np.asarray(data)[:, :, :3]).save(ARGS.save_frame)
            print(f'wrote {ARGS.save_frame}')
            break
        if ARGS.steps and step >= ARGS.steps:
            break

    print(f'stopped after {step} render steps '
          f'({context.current_time:.1f} s simulated)')
    simulation_app.close()


if __name__ == '__main__':
    main()
