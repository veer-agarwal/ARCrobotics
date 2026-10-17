"""ARC simulator: integration, not copies.

This package owns the simulator-independent contract, scenarios, the launcher
and the checks. The robot stack, the CV stack and the simulators themselves
are pinned dependencies in arc.repos, checked out under deps/.
"""
