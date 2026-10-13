"""Runtime parameters, read from the committed JSON beside the Sentry asset.

Nothing here touches controls_odin1_nav. See arc_isaac/assets/build_params.py
for where the numbers come from. Pure standard library.
"""
import json

from . import paths

PARAMS_FILE = ('sentry', 'sentry_params.json')


def load():
    path = paths.asset(*PARAMS_FILE)
    try:
        with open(path, encoding='utf-8') as handle:
            return json.load(handle)
    except FileNotFoundError:
        raise SystemExit(f'missing {path}\nbuild it with: '
                         'scripts/build_assets.sh') from None
