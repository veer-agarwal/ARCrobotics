from ultraviolet_referee_sim.graph_check import compare_snapshots
from ultraviolet_referee_sim.graph_check import EXPECTED_SNAPSHOT
from ultraviolet_referee_sim.graph_check import GraphSnapshot
from ultraviolet_referee_sim.graph_check import normalize_endpoints
from ultraviolet_referee_sim.graph_check import target_node_count


def test_normalize_endpoints_keeps_every_advertised_type():
    assert normalize_endpoints([("/state", ["type/A", "type/B"])]) == {
        ("/state", "type/A"),
        ("/state", "type/B"),
    }


def test_expected_graph_passes():
    assert compare_snapshots(EXPECTED_SNAPSHOT) == []


def test_standard_parameter_services_are_optional():
    actual = GraphSnapshot(
        publishers=EXPECTED_SNAPSHOT.publishers,
        subscribers=EXPECTED_SNAPSHOT.subscribers,
        service_servers=frozenset(),
        service_clients=EXPECTED_SNAPSHOT.service_clients,
    )

    assert compare_snapshots(actual) == []


def test_duplicate_target_node_names_are_counted():
    assert target_node_count(
        [
            ("fake_referee", "/"),
            ("unrelated", "/"),
            ("fake_referee", "/"),
        ]
    ) == 2


def test_motion_publisher_is_rejected():
    actual = GraphSnapshot(
        publishers=EXPECTED_SNAPSHOT.publishers
        | {("/cmd_vel", "geometry_msgs/msg/Twist")},
        subscribers=EXPECTED_SNAPSHOT.subscribers,
        service_servers=EXPECTED_SNAPSHOT.service_servers,
        service_clients=EXPECTED_SNAPSHOT.service_clients,
    )

    assert compare_snapshots(actual) == [
        "unexpected publishers: /cmd_vel [geometry_msgs/msg/Twist]"
    ]


def test_robot_control_subscriber_is_rejected():
    actual = GraphSnapshot(
        publishers=EXPECTED_SNAPSHOT.publishers,
        subscribers=EXPECTED_SNAPSHOT.subscribers
        | {
            (
                "/robot_control",
                "rm_decision_interfaces/msg/RobotControl",
            )
        },
        service_servers=EXPECTED_SNAPSHOT.service_servers,
        service_clients=EXPECTED_SNAPSHOT.service_clients,
    )

    assert compare_snapshots(actual) == [
        "unexpected subscribers: /robot_control "
        "[rm_decision_interfaces/msg/RobotControl]"
    ]


def test_missing_simulator_command_subscriber_is_rejected():
    actual = GraphSnapshot(
        publishers=EXPECTED_SNAPSHOT.publishers,
        subscribers=frozenset(),
        service_servers=EXPECTED_SNAPSHOT.service_servers,
        service_clients=EXPECTED_SNAPSHOT.service_clients,
    )

    assert compare_snapshots(actual) == [
        "missing subscribers: /referee_sim/set_game_status "
        "[rm_decision_interfaces/msg/GameStatus]",
        "missing subscribers: /referee_sim/set_robot_status "
        "[rm_decision_interfaces/msg/RobotStatus]",
    ]


def test_action_derived_endpoints_are_rejected():
    actual = GraphSnapshot(
        publishers=EXPECTED_SNAPSHOT.publishers
        | {
            (
                "/navigate_to_pose/_action/status",
                "action_msgs/msg/GoalStatusArray",
            )
        },
        subscribers=EXPECTED_SNAPSHOT.subscribers,
        service_servers=EXPECTED_SNAPSHOT.service_servers
        | {
            (
                "/navigate_to_pose/_action/send_goal",
                "nav2_msgs/action/NavigateToPose_SendGoal",
            )
        },
        service_clients=EXPECTED_SNAPSHOT.service_clients,
    )

    assert compare_snapshots(actual) == [
        "unexpected publishers: /navigate_to_pose/_action/status "
        "[action_msgs/msg/GoalStatusArray]",
        "unexpected service_servers: /navigate_to_pose/_action/send_goal "
        "[nav2_msgs/action/NavigateToPose_SendGoal]",
    ]


def test_missing_state_publisher_is_rejected():
    missing = ("/game_status", "rm_decision_interfaces/msg/GameStatus")
    actual = GraphSnapshot(
        publishers=EXPECTED_SNAPSHOT.publishers - {missing},
        subscribers=EXPECTED_SNAPSHOT.subscribers,
        service_servers=EXPECTED_SNAPSHOT.service_servers,
        service_clients=EXPECTED_SNAPSHOT.service_clients,
    )

    assert compare_snapshots(actual) == [
        "missing publishers: /game_status "
        "[rm_decision_interfaces/msg/GameStatus]"
    ]
