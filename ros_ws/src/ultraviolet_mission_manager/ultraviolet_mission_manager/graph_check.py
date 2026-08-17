#!/usr/bin/env python3
"""Verify the mission manager's exact decision-only ROS graph."""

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
        ("/mission/state", "std_msgs/msg/String"),
        ("/parameter_events", "rcl_interfaces/msg/ParameterEvent"),
        ("/rosout", "rcl_interfaces/msg/Log"),
    }
)
EXPECTED_SUBSCRIBERS: EndpointSet = frozenset(
    {
        ("/game_status", "rm_decision_interfaces/msg/GameStatus"),
        ("/robot_status", "rm_decision_interfaces/msg/RobotStatus"),
    }
)
EXPECTED_SERVICE_SERVERS: EndpointSet = frozenset(
    {
        (
            "/mission_manager/describe_parameters",
            "rcl_interfaces/srv/DescribeParameters",
        ),
        (
            "/mission_manager/get_parameter_types",
            "rcl_interfaces/srv/GetParameterTypes",
        ),
        (
            "/mission_manager/get_parameters",
            "rcl_interfaces/srv/GetParameters",
        ),
        (
            "/mission_manager/list_parameters",
            "rcl_interfaces/srv/ListParameters",
        ),
        (
            "/mission_manager/set_parameters",
            "rcl_interfaces/srv/SetParameters",
        ),
        (
            "/mission_manager/set_parameters_atomically",
            "rcl_interfaces/srv/SetParametersAtomically",
        ),
    }
)


def normalize_endpoints(entries: NamesAndTypes) -> EndpointSet:
    """Flatten graph names and type lists into endpoint pairs."""
    return frozenset(
        (name, endpoint_type)
        for name, endpoint_types in entries
        for endpoint_type in endpoint_types
    )


def target_node_count(entries: NodeNamesAndNamespaces) -> int:
    """Count root-namespace mission manager nodes."""
    return entries.count(("mission_manager", "/"))


@dataclass(frozen=True)
class GraphSnapshot:
    """Store every endpoint owned by one node."""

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
    """Return endpoint differences from the approved graph."""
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
        if label == "service_servers":
            continue
        for endpoint in sorted(expected_endpoints - actual_endpoints):
            differences.append(
                f"missing {label}: {endpoint[0]} [{endpoint[1]}]"
            )
    return differences


def read_snapshot(node: Node) -> GraphSnapshot:
    """Read the endpoints owned by /mission_manager."""
    name = "mission_manager"
    namespace = "/"
    return GraphSnapshot(
        publishers=normalize_endpoints(
            node.get_publisher_names_and_types_by_node(name, namespace)
        ),
        subscribers=normalize_endpoints(
            node.get_subscriber_names_and_types_by_node(name, namespace)
        ),
        service_servers=normalize_endpoints(
            node.get_service_names_and_types_by_node(name, namespace)
        ),
        service_clients=normalize_endpoints(
            node.get_client_names_and_types_by_node(name, namespace)
        ),
    )


def wait_for_stable_snapshot(
    node: Node, timeout_sec: float = 10.0, stable_sec: float = 2.0
) -> GraphSnapshot:
    """Wait for one complete, stable graph-discovery interval."""
    deadline = time.monotonic() + timeout_sec
    stable_since = None
    previous = None
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        count = target_node_count(node.get_node_names_and_namespaces())
        if count > 1:
            raise RuntimeError(
                f"found {count} nodes named /mission_manager; expected one"
            )
        if count == 0:
            stable_since = None
            previous = None
            continue
        snapshot = read_snapshot(node)
        if snapshot != previous:
            previous = snapshot
            stable_since = time.monotonic()
            continue
        if (
            stable_since is not None
            and time.monotonic() - stable_since >= stable_sec
        ):
            return snapshot
    raise RuntimeError("/mission_manager graph did not become stable")


def print_differences(differences: Iterable[str]) -> None:
    """Write graph differences."""
    print("Mission graph check failed:", file=sys.stderr)
    for difference in differences:
        print(f"- {difference}", file=sys.stderr)


def main(args=None) -> None:
    """Run the live mission endpoint allowlist check."""
    rclpy.init(args=args)
    node = Node("mission_graph_check")
    try:
        differences = compare_snapshots(wait_for_stable_snapshot(node))
    except RuntimeError as error:
        print(f"Mission graph check failed: {error}", file=sys.stderr)
        raise SystemExit(1) from error
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if differences:
        print_differences(differences)
        raise SystemExit(1)
    print("Mission graph check passed: exact decision-only endpoint set.")


if __name__ == "__main__":
    main()
