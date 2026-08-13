#!/usr/bin/env python3
"""Verify that the fake referee exposes only its approved ROS endpoints."""

from __future__ import annotations

from dataclasses import dataclass
import sys
import time
from typing import FrozenSet
from typing import Iterable
from typing import List
from typing import Sequence
from typing import Tuple

import rclpy
from rclpy.node import Node


Endpoint = Tuple[str, str]
EndpointSet = FrozenSet[Endpoint]
NamesAndTypes = Sequence[Tuple[str, Sequence[str]]]
NodeNamesAndNamespaces = Sequence[Tuple[str, str]]


EXPECTED_PUBLISHERS: EndpointSet = frozenset(
    {
        ("/all_robot_hp", "rm_decision_interfaces/msg/AllRobotHP"),
        ("/game_status", "rm_decision_interfaces/msg/GameStatus"),
        ("/parameter_events", "rcl_interfaces/msg/ParameterEvent"),
        ("/robot_status", "rm_decision_interfaces/msg/RobotStatus"),
        ("/rosout", "rcl_interfaces/msg/Log"),
    }
)

EXPECTED_SUBSCRIBERS: EndpointSet = frozenset(
    {
        (
            "/referee_sim/set_game_status",
            "rm_decision_interfaces/msg/GameStatus",
        ),
        (
            "/referee_sim/set_robot_status",
            "rm_decision_interfaces/msg/RobotStatus",
        ),
    }
)

EXPECTED_SERVICE_SERVERS: EndpointSet = frozenset(
    {
        (
            "/fake_referee/describe_parameters",
            "rcl_interfaces/srv/DescribeParameters",
        ),
        (
            "/fake_referee/get_parameter_types",
            "rcl_interfaces/srv/GetParameterTypes",
        ),
        ("/fake_referee/get_parameters", "rcl_interfaces/srv/GetParameters"),
        ("/fake_referee/list_parameters", "rcl_interfaces/srv/ListParameters"),
        ("/fake_referee/set_parameters", "rcl_interfaces/srv/SetParameters"),
        (
            "/fake_referee/set_parameters_atomically",
            "rcl_interfaces/srv/SetParametersAtomically",
        ),
    }
)


def normalize_endpoints(entries: NamesAndTypes) -> EndpointSet:
    """Flatten ROS graph names and type lists into exact endpoint pairs."""
    return frozenset(
        (name, endpoint_type)
        for name, endpoint_types in entries
        for endpoint_type in endpoint_types
    )


def target_node_count(entries: NodeNamesAndNamespaces) -> int:
    """Count exact root-namespace fake referee node names."""
    return entries.count(("fake_referee", "/"))


@dataclass(frozen=True)
class GraphSnapshot:
    """Store every ROS graph endpoint owned by one node."""

    publishers: EndpointSet
    subscribers: EndpointSet
    service_servers: EndpointSet
    service_clients: EndpointSet


EXPECTED_SNAPSHOT = GraphSnapshot(
    publishers=EXPECTED_PUBLISHERS,
    subscribers=EXPECTED_SUBSCRIBERS,
    service_servers=EXPECTED_SERVICE_SERVERS,
    service_clients=frozenset(),
)


def compare_snapshots(
    actual: GraphSnapshot, expected: GraphSnapshot = EXPECTED_SNAPSHOT
) -> List[str]:
    """Return readable differences between an actual and approved graph."""
    differences = []
    for label in (
        "publishers",
        "subscribers",
        "service_servers",
        "service_clients",
    ):
        actual_endpoints = getattr(actual, label)
        expected_endpoints = getattr(expected, label)
        for endpoint in sorted(actual_endpoints - expected_endpoints):
            differences.append(
                f"unexpected {label}: {endpoint[0]} [{endpoint[1]}]"
            )
        # A node can disable its standard parameter services. They are safe
        # when present, but the state-only boundary does not require them.
        if label == "service_servers":
            continue
        for endpoint in sorted(expected_endpoints - actual_endpoints):
            differences.append(
                f"missing {label}: {endpoint[0]} [{endpoint[1]}]"
            )
    return differences


def read_snapshot(node: Node) -> GraphSnapshot:
    """Read all ROS endpoint classes owned by the root /fake_referee node."""
    node_name = "fake_referee"
    node_namespace = "/"
    return GraphSnapshot(
        publishers=normalize_endpoints(
            node.get_publisher_names_and_types_by_node(
                node_name, node_namespace
            )
        ),
        subscribers=normalize_endpoints(
            node.get_subscriber_names_and_types_by_node(
                node_name, node_namespace
            )
        ),
        service_servers=normalize_endpoints(
            node.get_service_names_and_types_by_node(
                node_name, node_namespace
            )
        ),
        service_clients=normalize_endpoints(
            node.get_client_names_and_types_by_node(
                node_name, node_namespace
            )
        ),
    )


def wait_for_stable_snapshot(
    node: Node, timeout_sec: float = 10.0, stable_sec: float = 2.0
) -> GraphSnapshot:
    """Wait for the target node and a complete ROS graph discovery interval."""
    deadline = time.monotonic() + timeout_sec
    stable_since = None
    previous = None
    last_error = None

    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        target_count = target_node_count(node.get_node_names_and_namespaces())
        if target_count > 1:
            raise RuntimeError(
                f"found {target_count} nodes named /fake_referee; expected one"
            )
        if target_count == 0:
            stable_since = None
            previous = None
            continue

        try:
            snapshot = read_snapshot(node)
        # The target can exit between the four graph queries.
        except RuntimeError as error:
            last_error = error
            stable_since = None
            previous = None
            continue

        if snapshot != previous:
            previous = snapshot
            stable_since = time.monotonic()
            continue
        if (
            stable_since is not None
            and time.monotonic() - stable_since >= stable_sec
        ):
            return snapshot

    detail = f": {last_error}" if last_error is not None else ""
    raise RuntimeError(f"/fake_referee graph did not become stable{detail}")


def print_differences(differences: Iterable[str]) -> None:
    """Write graph differences in a readable form."""
    print("Fake referee graph check failed:", file=sys.stderr)
    for difference in differences:
        print(f"- {difference}", file=sys.stderr)


def main(args=None) -> None:
    """Run the live /fake_referee endpoint allowlist check."""
    rclpy.init(args=args)
    node = Node("fake_referee_graph_check")
    try:
        snapshot = wait_for_stable_snapshot(node)
        differences = compare_snapshots(snapshot)
    except RuntimeError as error:
        print(
            f"Fake referee graph check failed: {error}", file=sys.stderr
        )
        raise SystemExit(1) from error
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if differences:
        print_differences(differences)
        raise SystemExit(1)
    print("Fake referee graph check passed: exact state-only endpoint set.")


if __name__ == "__main__":
    main()
