#!/usr/bin/env python3
"""Check real simulated lidar -> production OctoMap -> Nav2 OccupancyGrid."""
import argparse
import json
import os
from pathlib import Path
import time

import rclpy
import yaml
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from octomap_msgs.msg import Octomap
from rcl_interfaces.srv import GetParameters


def region_values(grid, x0, x1, y0, y1):
    r = grid.info.resolution
    origin = grid.info.origin.position
    return [grid.data[y * grid.info.width + x]
            for y in range(grid.info.height) for x in range(grid.info.width)
            if x0 <= origin.x + (x + .5) * r <= x1
            and y0 <= origin.y + (y + .5) * r <= y1]


# Fixture heights in worlds/mapping_threshold.sdf, around the profile's floor tolerance.
LOW_M, BOUNDARY_M, HIGH_M = .06, .075, .09
LOW, BOUNDARY, HIGH = '6cm', '7.5cm', '9cm'
PROFILE = Path(os.environ.get('CONTROLS_ODIN1_DIR', '/deps/controls_odin1_nav'),
               'config/deployments/shanghai_sentry.yaml')


def profile_floor_tolerance():
    """The Sentry deployment's floor tolerance, which the production launch applies."""
    return float(yaml.safe_load(PROFILE.read_text())['mapping']['ground_maximum_height_m'])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', required=True)
    args = parser.parse_args()
    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('arc_mapping_check')
    latest = {}
    subscriptions = []
    for topic, kind in [('/mapping/occupancy', OccupancyGrid), ('/map', OccupancyGrid),
                        ('/octomap_binary', Octomap)]:
        qos = QoSProfile(depth=1)
        if kind is OccupancyGrid:
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        subscriptions.append(node.create_subscription(
            kind, topic, lambda msg, key=topic: latest.update({key: msg}), qos))
    threshold = profile_floor_tolerance()
    assert LOW_M < threshold < HIGH_M, (
        f'The {threshold * 100:g} cm floor tolerance in {PROFILE} is outside the '
        f'{LOW_M * 100:g}/{HIGH_M * 100:g} cm fixtures: resize them in mapping_threshold.sdf')
    report = {'passed': False, 'threshold_m': threshold, 'profile': str(PROFILE),
              'source': 'Gazebo lidar; production calibrated OctoMap and 2D projection',
              'boundary_note': 'The boundary fixture is reported; the exact boundary is '
                               'checked by the Controls C++ unit test.'}

    def wait(predicate, seconds, error):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if predicate():
                return
        raise AssertionError(error)

    try:
        wait(lambda: len(latest) == 3, 90, 'Missing OctoMap or 2D occupancy streams')
        nodes = set(node.get_node_names())
        assert {'octomap_server', 'mapping_cloud_filter', 'mapping_occupancy_relay'} <= nodes
        forbidden = {'controller_server', 'planner_server', 'bt_navigator',
                     'mission_manager', 'sentry_behavior', 'mcu_velocity_adapter'}
        assert not nodes & forbidden, f'Unexpected navigation/control nodes: {nodes & forbidden}'
        client = node.create_client(GetParameters, '/octomap_server/get_parameters')
        assert client.wait_for_service(timeout_sec=10)
        request = GetParameters.Request(names=['calibrated_ground_max_height'])
        future = client.call_async(request)
        wait(future.done, 10, 'Cannot read ground threshold')
        running = future.result().values[0].double_value
        assert abs(running - threshold) < 1e-9, (
            f'octomap_server uses a {running} m floor tolerance; the profile says {threshold} m')
        # Wait through several confirmed obstacle observations, independent of RTF.
        def fixtures_ready():
            grid = latest['/mapping/occupancy']
            low = region_values(grid, -.5, .5, -2.9, -2.5)
            high = region_values(grid, -.5, .5, -.5, -.1)
            return low.count(0) >= 3 and 100 in high
        wait(fixtures_ready, 120, f'{LOW} free / {HIGH} occupied fixtures did not appear')
        grid = latest['/mapping/occupancy']
        report['fixtures'] = {}
        for name, y in [(LOW, -2.7), (BOUNDARY, -1.5), (HIGH, -.3)]:
            values = region_values(grid, -.5, .5, y-.2, y+.2)
            report['fixtures'][name] = {str(v): values.count(v) for v in (-1, 0, 100)}
        assert report['fixtures'][LOW]['100'] == 0, f'{LOW} fixture marked as obstacle'
        assert report['fixtures'][HIGH]['100'] > 0, f'{HIGH} fixture not marked'
        assert grid.header.frame_id == 'map'
        assert latest['/octomap_binary'].data, 'Empty 3D OctoMap'
        # Relay may be one update behind. Require an exact same-grid delivery.
        wait(lambda: latest['/map'].info == latest['/mapping/occupancy'].info
             and latest['/map'].data == latest['/mapping/occupancy'].data,
             10, '/map differs from the flattened occupancy grid')
        report.update(passed=True, width=grid.info.width, height=grid.info.height,
                      resolution=grid.info.resolution, frame=grid.header.frame_id,
                      octomap_bytes=len(latest['/octomap_binary'].data), nodes=sorted(nodes))
    except Exception as error:
        report['error'] = str(error)
        raise
    finally:
        (output / 'mapping.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
