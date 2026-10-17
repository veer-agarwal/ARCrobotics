# 0002: Use a ROS 2 Humble Container

- Status: accepted
- Date: 2026-07-22

## Context

The Jetson host uses Ubuntu 24.04. The Odin1 driver documents ROS 2 Humble on
Ubuntu 22.04. A direct Humble host installation would use an unsupported Ubuntu
version.

## Decision

Use one Ubuntu 22.04 and ROS 2 Humble container. Use it for the Odin1 driver,
mapping, and RViz.

Do not add a ROS 2 Jazzy container without a clear requirement.

## Effects

- The container matches the driver environment.
- ROS packages stay separate from the host.
- Humble has less support time than Jazzy.
- USB and X11 need explicit container access.
- A new Jetson Linux version needs a new hardware test.

## Follow-up result

The container works on ARM64 Ubuntu 24.04 and Jetson Linux R39.2. The driver
uses USB 3.2. Compose supplies NVIDIA GPU devices. RViz uses NVIDIA OpenGL.
