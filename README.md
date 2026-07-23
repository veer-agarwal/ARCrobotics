# Controls Odin1 Nav

This repository will contain the ROS2 enviorment and infra needed for Autonomous Navigation with Nav2. The target hardware is a Jetson Orin Nano Developer Kit (8 GB), as well as a Manifold Tech Odin1 Spatial Memory Module. The Odin1 is an external SLAM module, and is the only suite of sensors that will be used for mapping and localization.

This is maintained by the Controls Subteam at NYU ARC: Team Ultraviolet.

## Current Development Goals

Bring up the Jetson and Odin1 as a handheld rig and verify that it can:

1. publish sensor and pose data;
2. build and save a map of an arbitrary room;
3. relocalize within that saved map; and
4. expose a valid ROS transform tree.


## Status

Initial project setup. No ROS workspace or container image has been created
yet.

