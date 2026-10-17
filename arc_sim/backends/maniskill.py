"""ManiSkill/SAPIEN backend: not implemented.

The backend is undecided until the AGX benchmark has run (docs/BENCHMARK.md).
Only installability and benchmark scaffolding exist, under bench/.
"""
NAME = 'maniskill'


def capability_errors(scenario):
    return ['the maniskill backend is not implemented yet; it is under evaluation. '
            'Run its installability check instead:  ./arc bench gate1 maniskill']
