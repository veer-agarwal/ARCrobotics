"""Skip helpers for tests that read the pinned dependencies."""
import os
import unittest

from arc_sim import paths


def needs(name):
    present = os.path.isdir(paths.dep(name))
    return unittest.skipUnless(present, f'{name} is not checked out (run ./arc bootstrap)')
