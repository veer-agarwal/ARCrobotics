import os

# Host detection (arc_sim/hostgpu.host_kind) gives the same answer on every
# machine that runs the suite, so a Mac checks the Linux paths too. Tests for
# another host set ARC_HOST_KIND themselves.
os.environ.setdefault('ARC_HOST_KIND', 'linux')
