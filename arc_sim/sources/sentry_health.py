"""The Sentry's HP scale for the host code, read from the simulator's own definition
(simulation/sentry_sim/sentry_sim/health.py), so the scale is written in one place.

    MAX_HP                 400: real competition HP, 0 to MAX_HP
    VALIDATION_MINIMUM_HP  252: the default rules' retreat boundary
"""
import os
import runpy

from .. import paths

SOURCE = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'sentry_sim', 'health.py')
_VALUES = runpy.run_path(SOURCE)
MAX_HP = int(_VALUES['SENTRY_MAX_HP'])
VALIDATION_MINIMUM_HP = int(_VALUES['VALIDATION_MINIMUM_HP'])
