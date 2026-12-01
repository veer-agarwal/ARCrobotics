import os

# Host detection (arc_sim/hostgpu.host_kind) gives the same answer on every
# machine that runs the suite, so a Mac checks the Linux paths too. Tests for
# another host set ARC_HOST_KIND themselves.
os.environ.setdefault('ARC_HOST_KIND', 'linux')

# A PC may move its runs to another ROS domain (arc_sim/scenario.DOMAIN_VARIABLE).
# The suite checks the scenario files' own domain; tests of the override set it.
os.environ.pop('ARC_ROS_DOMAIN_ID', None)
