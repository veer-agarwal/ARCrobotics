"""Write the runtime parameters the simulation needs, as committed JSON.

    python3 -m arc_isaac.assets.build_params

Writes assets/sentry/sentry_params.json. Plain Python 3; no Isaac Sim.

The simulation must run with no controls_odin1_nav checkout present, so it
cannot read sentry_dims.xacro or sentry.urdf.xacro when it starts. This step
reads them once, at build time, and commits the numbers next to the USD they
describe. sources.lock pins the files it came from, so a stale copy is caught
by scripts/check_sources.py like a stale asset.
"""
import json
import os
import sys

sys.path.insert(0, os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..')))
from arc_isaac import paths  # noqa: E402
from arc_isaac.sources import camera_model, odin1_model, sentry_dims  # noqa: E402


def build():
    dims = sentry_dims.load()
    derived = sentry_dims.derived(dims)
    return {
        'generated_by': 'arc_isaac.assets.build_params',
        'dims': dims,
        'derived': {
            'body_mass': derived['body_mass'],
            'body_com_z': derived['body_com_z'],
            'pitch_lower': derived['pitch_lower'],
            'pitch_upper': derived['pitch_upper'],
            'module_positions': {k: list(v) for k, v
                                 in derived['module_positions'].items()},
        },
        'camera': camera_model.load(),
        'odin1': odin1_model.load(),
    }


def main():
    out = paths.asset('sentry', 'sentry_params.json')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', encoding='utf-8') as handle:
        json.dump(build(), handle, indent=2, sort_keys=True)
        handle.write('\n')
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
