"""Simulator backends. Each one runs a scenario behind the same contract."""
from . import gazebo

BACKENDS = {gazebo.NAME: gazebo}


def get(name):
    return BACKENDS[name]
