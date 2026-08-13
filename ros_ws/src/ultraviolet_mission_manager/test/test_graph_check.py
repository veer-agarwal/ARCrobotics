from ultraviolet_mission_manager.graph_check import compare_snapshots
from ultraviolet_mission_manager.graph_check import EXPECTED_SNAPSHOT
from ultraviolet_mission_manager.graph_check import GraphSnapshot
from ultraviolet_mission_manager.graph_check import target_node_count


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
        [("mission_manager", "/"), ("mission_manager", "/")]
    ) == 2


def test_velocity_publisher_is_rejected():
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


def test_robot_control_publisher_is_rejected():
    actual = GraphSnapshot(
        publishers=EXPECTED_SNAPSHOT.publishers
        | {
            (
                "/robot_control",
                "rm_decision_interfaces/msg/RobotControl",
            )
        },
        subscribers=EXPECTED_SNAPSHOT.subscribers,
        service_servers=EXPECTED_SNAPSHOT.service_servers,
        service_clients=EXPECTED_SNAPSHOT.service_clients,
    )
    assert compare_snapshots(actual) == [
        "unexpected publishers: /robot_control "
        "[rm_decision_interfaces/msg/RobotControl]"
    ]


def test_navigation_action_client_is_rejected():
    actual = GraphSnapshot(
        publishers=EXPECTED_SNAPSHOT.publishers,
        subscribers=EXPECTED_SNAPSHOT.subscribers,
        service_servers=EXPECTED_SNAPSHOT.service_servers,
        service_clients={
            (
                "/navigate_to_pose/_action/send_goal",
                "nav2_msgs/action/NavigateToPose_SendGoal",
            )
        },
    )
    assert compare_snapshots(actual) == [
        "unexpected service_clients: /navigate_to_pose/_action/send_goal "
        "[nav2_msgs/action/NavigateToPose_SendGoal]"
    ]
