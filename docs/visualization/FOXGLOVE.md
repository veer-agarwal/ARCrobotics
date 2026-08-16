# View Jetson ROS Data with Foxglove

Foxglove is not a working live connection in the current project. ADR 0006
removed `foxglove_bridge`, its launch file, port, and procedure. Do not expect
`ws://<jetson>:8765` to connect.

Use [Windows App](WINDOWS_APP.md) and local RViz for the supported remote
desktop workflow. Use this document as the implementation boundary for a
future Foxglove connection.

## Proposed connection

The proposed data path is:

```text
Foxglove on the Mac
  -> ws://127.0.0.1:8765
  -> SSH tunnel
  -> Jetson 127.0.0.1:8765
  -> foxglove_bridge in the project ROS 2 container
  -> selected read-only ROS topics
```

The bridge must bind only to Jetson localhost. Do not expose an unauthenticated
Foxglove WebSocket on Wi-Fi.

## Required project work

Before an operator follows connection steps, the repository must:

1. Add the ROS 2 Humble `foxglove_bridge` package to the project image.
2. Pin or record the package version.
3. Start the bridge inside the same ROS graph as the selected project mode.
4. Bind the bridge to `127.0.0.1:8765` on the Jetson host.
5. Allow subscriptions only to the topics required for visualization.
6. Disable remote publications, services, parameters, and asset access.
7. Add an SSH tunnel alias for Mac port `8765`.
8. Test TF, occupancy grid, path, odometry, and point-cloud displays.
9. Measure Jetson CPU, memory, and Wi-Fi load with dense clouds enabled.
10. Add a decision record that supersedes ADR 0006.

These actions are not implemented by this documentation change.

## Proposed topic set

Start with the smallest read-only set:

| Topic | Purpose |
|---|---|
| `/tf` and `/tf_static` | Frame transforms. |
| `/robot/odometry` | Level project pose. |
| `/mapping/occupancy` | Live map during mapping. |
| `/map` | Loaded Nav2 occupancy map. |
| `/odin1/cloud_obstacles` | Filtered live obstacles. |
| `/global_costmap/costmap` | Planning costmap. |
| `/local_costmap/costmap` | Navigation costmap. |
| `/plan` | Global path. |
| `/local_plan` | Controller path. |

Do not enable `/odin1/cloud_raw` or `/odin1/cloud_slam` by default. Dense
clouds can consume substantial Wi-Fi bandwidth and Jetson memory.

## Proposed Mac tunnel

After the bridge exists and listens only on Jetson localhost, add this entry
to the Mac file `~/.ssh/config`:

```sshconfig
Host jetson-foxglove
    HostName 192.168.12.179
    User safal
    IdentityFile ~/.ssh/id_ed25519_jetson
    IdentitiesOnly yes
    LocalForward 8765 127.0.0.1:8765
    ExitOnForwardFailure yes
    ServerAliveInterval 30
    ServerAliveCountMax 3
```

Update `HostName` if the Jetson address changes.

Start the proposed tunnel on the Mac:

```bash
ssh -fN jetson-foxglove
```

In Foxglove on the Mac, add a **Foxglove WebSocket** connection with this URL:

```text
ws://127.0.0.1:8765
```

This connection will fail until the required project work is implemented.

## Safety boundary

The remote view must remain read-only. It must not publish Nav2 goals, call
services, change parameters, or send velocity commands. Navigation mode can
publish `/cmd_vel`; a visualization client must not become a motion-control
path.

Read [ADR 0004](../decisions/0004-remote-visualization-through-foxglove.md)
for the historical design and
[ADR 0006](../decisions/0006-retire-remote-visualization-bridge.md) for the
accepted removal decision.
