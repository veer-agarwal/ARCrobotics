"""Simulator backends. Each one runs a scenario behind the same contract."""
from . import gazebo, maniskill

BACKENDS = {gazebo.NAME: gazebo, maniskill.NAME: maniskill}


def get(name):
    return BACKENDS[name]
