# Shanghai sentry live mapping captures

These screenshots were captured from the real Odin1 on the Shanghai sentry in
Foxglove over a loopback-only SSH tunnel on 2026-08-23. They show the live
`/mapping/cloud_filtered` point cloud and `/mapping/occupancy` grid using the
tracked `config/deployments/shanghai_sentry.yaml` profile.

Stationary acceptance evidence from six live frames:

- 102,164 filtered points checked in `turret_link`;
- fitted floor median: -0.0006 m from the robot z=0 plane;
- points remaining inside the configured robot body: 0;
- mapper output rate: approximately 1.7 Hz;
- Odin map, source cloud, Nav2 map, metadata, and sealed runtime deployment
  were saved successfully on the Jetson.

The saved-map relocalization and planning screenshot pass was started but not
completed before this hardware session ended. Do not treat these mapping
images alone as localization or motion acceptance.
