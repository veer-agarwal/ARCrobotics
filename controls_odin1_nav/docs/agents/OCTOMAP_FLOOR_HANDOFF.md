# OctoMap Floor Debug Handoff

Use this file when clear floor becomes black in mapping mode.

## Current status

The active mapping path uses `calibrated_octomap_server`. It classifies floor
by height in `turret_link`. It does not use the stock PCL plane fit.

The 2026-08-12 stationary hardware test passed the front-floor check. A later
audit found a separate near-field self-return at the lidar axes. The two-lobe
filter removed it. A later stationary session saved the corrected map,
relocalized at the unchanged pose, and produced live Nav2 paths. A slow moving
map remains necessary for mapping-quality acceptance.

Do not use a map made while the floor was black. Existing occupied evidence
does not disappear when code or parameters change. Always start a new map name
after a mapping change.

## Start a clean test

First, copy the current unbound profile:

```bash
cp config/deployments/current_test_setup.yaml \
  config/deployments/floor_check_01.yaml
```

Set a new `profile.name` and `map.name` in the copy. Keep
`map.binding: null`. Keep the current mount unchanged.

Then run these commands on the Jetson host from the repository root:

```bash
./scripts/build.sh
./scripts/run.sh mapping config/deployments/floor_check_01.yaml --visualize
```

Keep clear floor from 0.25 m to 0.75 m directly in front of the robot. Keep one
real wall or item of furniture in view.

Wait for these messages:

```text
Device ready and streams activated
Using deterministic ground classification in 'turret_link'
```

Do not save the map during a diagnostic run.

## Check the result

In RViz, turn off **Odin Raw Cloud** and **Odin SLAM Cloud**. Inspect only
**Nav2 Occupancy Map**.

- White is observed free space.
- Black is occupied space.
- Gray is unobserved space.

Clear floor 0.25 m to 0.75 m ahead must be white. The real wall or furniture
must stay black. The robot body can hide the cell below it, so that cell can
stay gray. It must not become black on clear floor. In a clear scene, no black
strip can touch the lidar axes and no occupied cell can be within 0.30 m of
the sensor. The wider front-floor check alone does not detect this fault.

In a second host terminal, check the mapping rate:

```bash
sudo docker exec ultraviolet-odin1-mapping bash -lc \
  'source /opt/ros/humble/setup.bash && \
   source /workspace/ros_ws/install/setup.bash && \
   timeout 12 ros2 topic hz /mapping/occupancy'
```

Expect approximately 1.5 Hz to 2.0 Hz.

Check for mapping faults:

```bash
sudo docker logs ultraviolet-odin1-mapping 2>&1 | \
  grep -E 'RANSAC|No ground plane|Cannot classify|Message Filter dropping|heap|Segmentation fault'
```

No output is the expected result. Press `Ctrl+C` in the mapping terminal to
stop. A diagnostic run that did not call `save-map.sh` removes its empty map
reservation.

## If the floor is black

Do not increase the 0.04 m threshold first. Do these checks:

1. Confirm that the running process is `calibrated_octomap_server`.
2. Confirm that the resolved mapping output has `filter_ground_plane: false`.
3. Confirm that the physical mount matches the selected deployment profile.
   The square test rig uses `config/deployments/current_test_setup.yaml`.
4. Start with an unbound profile that has a new `map.name` to remove old
   occupied evidence.
5. Compare `/mapping/cloud_filtered` in `turret_link` with the occupancy map.
6. Record the position of false points before you change a self-filter box.
7. Confirm both `odin1.self_return_exclusions_m` boxes in the deployment
   profile match the measured self-return lobes.

Do not copy the ground settings from `nyu_rm_sentry`. That stack uses a level
Livox LiDAR, line-fit segmentation, LaserScan, and SLAM Toolbox. The Odin uses
its calibrated rolled frame, onboard SLAM, and OctoMap.

Read [ADR 0019](../decisions/0019-use-deterministic-octomap-ground-classification.md)
before you change the classifier. Read
[ADR 0020](../decisions/0020-filter-both-odin-self-return-lobes.md) before you
change the near-field boxes. Use the
[deployment profile guide](../integration/DEPLOYMENT_PROFILE.md) for profile
changes.
