# 0002: Select the ROS 2 container baseline

- Status: proposed
- Date: 2026-07-22

## Context

The Jetson host runs Ubuntu 24.04 on ARM64. ROS 2 Jazzy officially supports
that platform, but the current Odin ROS driver recommends ROS 2 Humble on
Ubuntu 22.04 and says Ubuntu 24.04 is not officially supported.

Installing Humble directly on the host would mismatch its supported Ubuntu
release. A container can provide the Ubuntu 22.04 userspace expected by the
vendor without changing the Jetson host.

## Proposed decision

Begin with a single Ubuntu 22.04 / ROS 2 Humble container for the Odin1 driver,
mapping experiments, and visualization tools.

Do not split the system across Humble and Jazzy containers unless a concrete
requirement makes that added complexity worthwhile.

## Tradeoffs

- Benefit: follows the Odin1 vendor's documented ROS 2 environment.
- Benefit: keeps ROS dependencies isolated from the Jetson host.
- Cost: Humble has a shorter remaining support lifetime than Jazzy.
- Cost: USB device access and graphical tools require explicit container
  configuration.
- Risk: the Jetson's newer Linux-for-Tegra release still needs to be verified
  with an Ubuntu 22.04 container and the vendor's ARM library.

