"""Tests for strict deployment profile validation and resolution."""

from copy import deepcopy
import hashlib
import importlib.util
import json
import multiprocessing
from pathlib import Path
import re
import sys
import time

import pytest
import yaml


MODULE_PATH = Path(__file__).parents[1] / "scripts" / "deployment_profile.py"
SPEC = importlib.util.spec_from_file_location("deployment_profile", MODULE_PATH)
deployment_profile = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = deployment_profile
SPEC.loader.exec_module(deployment_profile)

DeploymentProfileError = deployment_profile.DeploymentProfileError


def _set_goal_after_slow_load(profile_path, workspace, name, x_m, result_queue):
    """Widen the read-modify-write race in a child process."""
    original_load = deployment_profile.load_deployment_profile

    def slow_load(*args, **kwargs):
        profile = original_load(*args, **kwargs)
        time.sleep(0.2)
        return profile

    deployment_profile.load_deployment_profile = slow_load
    try:
        deployment_profile.set_goal(
            profile_path,
            name,
            x_m,
            0.0,
            0.0,
            workspace_root=workspace,
        )
    except Exception as error:  # pragma: no cover - reported in parent process
        result_queue.put(repr(error))
    else:
        result_queue.put(None)


def _seal_after_slow_write(profile_path, output, workspace, result_queue):
    """Widen the output creation race in a child process."""
    original_write = deployment_profile._atomic_write_yaml

    def slow_write(*args, **kwargs):
        time.sleep(0.2)
        return original_write(*args, **kwargs)

    deployment_profile._atomic_write_yaml = slow_write
    try:
        deployment_profile.seal_deployment_profile(
            profile_path, output, workspace_root=workspace
        )
    except Exception as error:  # pragma: no cover - reported in parent process
        result_queue.put(("error", str(error)))
    else:
        result_queue.put(("ok", ""))


def profile_data(map_name="test_map"):
    return {
        "schema_version": 1,
        "profile": {"name": "test_setup"},
        "frames": {
            "map": "map",
            "world": "odom",
            "imu": "imu",
            "lidar": "lidar",
            "rigid_body": "turret_link",
            "planar_body": "base_footprint",
        },
        "robot": {
            "footprint_m": [
                [0.1524, 0.1524],
                [0.1524, -0.1524],
                [-0.1524, -0.1524],
                [-0.1524, 0.1524],
            ],
            "footprint_padding_m": 0.02,
            "body_height_m": {"minimum": -0.02, "maximum": 0.50},
        },
        "odin1": {
            "body_to_imu": {
                "translation_m": [0.1524, 0.0, 0.11544],
                "quaternion_xyzw": [
                    0.730084,
                    0.031323,
                    -0.033541,
                    0.681814,
                ],
            },
            "minimum_range_m": 0.20,
            "self_return_exclusions_m": [
                {
                    "min_xyz": [0.03, 0.12, -0.21],
                    "max_xyz": [0.12, 0.25, -0.04],
                }
            ],
            "obstacle_height_m": {"minimum": 0.04, "maximum": 0.50},
            "clearing_height_m": {"minimum": -0.10, "maximum": 0.50},
        },
        "mapping": {
            "voxel_size_m": 0.075,
            "recording_voxel_size_m": 0.05,
            "maximum_publish_rate_hz": 2.0,
            "minimum_points": 100,
            "input_height_m": {"minimum": -0.04, "maximum": 0.50},
            "ground_maximum_height_m": 0.04,
            "map_saver": {
                "free_threshold": 0.25,
                "occupied_threshold": 0.65,
            },
            "octomap": {
                "resolution_m": 0.10,
                "maximum_range_m": 5.0,
                "occupancy_height_m": {"minimum": -0.30, "maximum": 1.0},
                "sensor_model": {
                    "hit": 0.70,
                    "miss": 0.40,
                    "minimum": 0.12,
                    "maximum": 0.97,
                },
            },
        },
        "nav2": {
            "inflation_radius_m": 0.18,
            "cost_scaling_factor": 3.0,
            "obstacle_max_range_m": 4.0,
            "clearing_max_range_m": 4.5,
            "collision_stop_margin_m": 0.10,
        },
        "mcu": {
            "wire_command_sign": {"vx": 1.0, "vy": -1.0, "wz": 1.0},
            "command_echo_sign": {"vx": -1.0, "vy": -1.0, "wz": 1.0},
            "firmware_angular_command_scale": 15000.0,
        },
        "map": {"name": map_name, "binding": None},
        "mission": {
            "required_goal_names": ["red_home", "blue_home", "objective"],
            "goals": {},
        },
    }


def write_profile(tmp_path, data=None):
    workspace = tmp_path / "workspace"
    (workspace / "runtime" / "maps").mkdir(parents=True)
    path = workspace / "profile.yaml"
    path.write_text(yaml.safe_dump(data or profile_data(), sort_keys=False))
    return workspace, path


def write_map(workspace, map_name="test_map"):
    directory = workspace / "runtime" / "maps" / map_name
    directory.mkdir()
    (directory / "odin_map.bin").write_bytes(b"odin-map")
    (directory / "source_cloud.pcd").write_bytes(b"pcd-cloud")
    # A 20 by 20 free map. Its world extent is 2 m square.
    header = b"P5\n20 20\n255\n"
    (directory / "nav2_map.pgm").write_bytes(header + bytes([254]) * 400)
    (directory / "nav2_map.yaml").write_text(
        yaml.safe_dump(
            {
                "image": "nav2_map.pgm",
                "mode": "trinary",
                "resolution": 0.1,
                "origin": [-1.0, -1.0, 0.0],
                "negate": 0,
                "occupied_thresh": 0.65,
                "free_thresh": 0.25,
            },
            sort_keys=False,
        )
    )
    return directory


def test_current_profile_validates_and_derives_existing_mount_transform():
    path = (
        Path(__file__).parents[4]
        / "config"
        / "deployments"
        / "current_test_setup.yaml"
    )
    profile = deployment_profile.load_deployment_profile(path)
    overlay = profile.mount_overlay()
    parameters = overlay["planar_robot_frame"]["ros__parameters"]

    assert profile.bound is False
    assert parameters["imu_to_body_translation"] == pytest.approx(
        [-0.141174, -0.128623, 0.008805], abs=5e-6
    )
    assert parameters["imu_to_body_quaternion_xyzw"] == pytest.approx(
        [-0.730084, -0.031323, 0.033541, 0.681814], abs=2e-6
    )
    body_minimum = overlay["mapping_cloud_filter"]["ros__parameters"][
        "body_exclusion_min"
    ]
    assert body_minimum == pytest.approx([-0.1724, -0.1724, -0.02])
    mcu_parameters = profile.nav2_overlay()["mcu_velocity_adapter"][
        "ros__parameters"
    ]
    assert mcu_parameters["wire_vx_sign"] == 1.0
    assert mcu_parameters["wire_vy_sign"] == -1.0
    assert mcu_parameters["echo_vx_sign"] == -1.0
    assert mcu_parameters["echo_vy_sign"] == -1.0


def test_legacy_profile_without_mcu_section_uses_current_board_defaults(tmp_path):
    data = profile_data()
    del data["mcu"]
    workspace, path = write_profile(tmp_path, data)
    profile = deployment_profile.load_deployment_profile(
        path, workspace_root=workspace
    )

    assert profile.data["mcu"] == deployment_profile.MCU_COMPATIBILITY_DEFAULT


def test_rejects_non_unit_mcu_axis_sign(tmp_path):
    data = profile_data()
    data["mcu"]["wire_command_sign"]["vy"] = 0.0
    workspace, path = write_profile(tmp_path, data)

    with pytest.raises(DeploymentProfileError, match="must be exactly -1 or 1"):
        deployment_profile.load_deployment_profile(path, workspace_root=workspace)


def test_mapping_allows_unbound_but_saved_modes_do_not(tmp_path):
    workspace, path = write_profile(tmp_path)
    profile = deployment_profile.load_deployment_profile(path, workspace_root=workspace)
    profile.validate_mode("mapping")
    with pytest.raises(DeploymentProfileError, match="sealed map binding"):
        profile.validate_mode("planning")

    directory = write_map(workspace)
    output = directory / "deployment.yaml"
    deployment_profile.seal_deployment_profile(
        path, output, workspace_root=workspace
    )
    sealed = deployment_profile.load_deployment_profile(
        output, workspace_root=workspace
    )
    with pytest.raises(DeploymentProfileError, match="unbound deployment profile"):
        sealed.validate_mode("mapping")


@pytest.mark.parametrize(
    "mutator, message",
    [
        (lambda data: data.update({"surprise": 1}), "unknown keys"),
        (
            lambda data: data["robot"].update({"footprint": []}),
            "unknown keys",
        ),
        (
            lambda data: data["odin1"]["body_to_imu"].update(
                {"translation_xyz": [0, 0, 0]}
            ),
            "unknown keys",
        ),
        (
            lambda data: data["odin1"]["body_to_imu"].update(
                {"quaternion_xyzw": [0, 0, 0, 0]}
            ),
            "quaternion cannot be zero",
        ),
        (
            lambda data: data["robot"].update(
                {"footprint_m": [[1, 1], [-1, -1], [1, -1], [-1, 1]]}
            ),
            "nonzero area",
        ),
    ],
)
def test_rejects_invalid_or_ambiguous_schema(tmp_path, mutator, message):
    data = deepcopy(profile_data())
    mutator(data)
    workspace, path = write_profile(tmp_path, data)
    with pytest.raises(DeploymentProfileError, match=message):
        deployment_profile.load_deployment_profile(path, workspace_root=workspace)


@pytest.mark.parametrize(
    "frame_key, invalid_name, required_name",
    [
        ("map", "arena_map", "map"),
        ("world", "world", "odom"),
        ("imu", "odin_imu", "imu"),
        ("lidar", "odin_lidar", "lidar"),
    ],
)
def test_rejects_changed_vendor_frame_names(
    tmp_path, frame_key, invalid_name, required_name
):
    data = profile_data()
    data["frames"][frame_key] = invalid_name
    workspace, path = write_profile(tmp_path, data)
    with pytest.raises(
        DeploymentProfileError,
        match=rf"frames\.{frame_key} must be '{required_name}'",
    ):
        deployment_profile.load_deployment_profile(path, workspace_root=workspace)


def test_allows_safe_project_frame_names(tmp_path):
    data = profile_data()
    data["frames"]["rigid_body"] = "sensor_turret"
    data["frames"]["planar_body"] = "navigation_base"
    workspace, path = write_profile(tmp_path, data)

    profile = deployment_profile.load_deployment_profile(
        path, workspace_root=workspace
    )

    assert profile.data["frames"]["rigid_body"] == "sensor_turret"
    assert profile.data["frames"]["planar_body"] == "navigation_base"


def test_materialize_writes_all_overlays_and_manifest(tmp_path):
    workspace, path = write_profile(tmp_path)
    output = tmp_path / "resolved"
    manifest_path = deployment_profile.materialize_deployment_profile(
        path, "mapping", output, workspace_root=workspace
    )
    manifest = json.loads(manifest_path.read_text())

    assert set(manifest["overlays"]) == {"mount", "octomap", "planner", "nav2"}
    assert manifest["map"]["bound"] is False
    assert manifest["mapping"] == {
        "recording_voxel_size_m": 0.05,
        "map_saver": {"free_threshold": 0.25, "occupied_threshold": 0.65},
    }
    for path_value in manifest["overlays"].values():
        overlay_path = Path(path_value)
        text = overlay_path.read_text()
        assert not re.search(r"(^|\s)[&*][A-Za-z0-9_-]+", text)
        assert isinstance(yaml.safe_load(text), dict)
    octomap = yaml.safe_load((output / "octomap.yaml").read_text())
    octomap_parameters = octomap["octomap_server"]["ros__parameters"]
    assert octomap_parameters["calibrated_ground_max_height"] == 0.04
    assert octomap_parameters["point_cloud_min_z"] == -0.04
    assert {
        key: octomap_parameters[key]
        for key in deployment_profile.OCTOMAP_POLICY
    } == deployment_profile.OCTOMAP_POLICY
    assert octomap["map_cloud_recorder"]["ros__parameters"]["voxel_size"] == 0.05


def test_mapping_launch_applies_base_policy_before_generated_overrides():
    launch_path = (
        Path(__file__).parents[1] / "launch" / "odin1_mapping.launch.py"
    )
    source = launch_path.read_text(encoding="utf-8")

    assert 'base_occupancy_config = os.path.join(' in source
    assert source.count("base_occupancy_config") == 4
    assert source.count("occupancy_config") >= 7
    assert "default_value=default_occupancy_config" not in source


def test_octomap_policy_change_changes_mapping_identity(tmp_path):
    workspace, path = write_profile(tmp_path)
    original = deployment_profile.load_deployment_profile(
        path, workspace_root=workspace
    ).mapping_configuration_id
    old_value = deployment_profile.OCTOMAP_POLICY["filter_speckles"]
    try:
        deployment_profile.OCTOMAP_POLICY["filter_speckles"] = not old_value
        changed = deployment_profile.load_deployment_profile(
            path, workspace_root=workspace
        ).mapping_configuration_id
    finally:
        deployment_profile.OCTOMAP_POLICY["filter_speckles"] = old_value

    assert changed != original


def test_mcu_calibration_does_not_change_mapping_identity(tmp_path):
    original_data = profile_data()
    workspace, original_path = write_profile(tmp_path, original_data)
    original = deployment_profile.load_deployment_profile(
        original_path, workspace_root=workspace
    )

    changed_data = deepcopy(original_data)
    changed_data["mcu"]["wire_command_sign"]["vy"] = 1.0
    changed_path = workspace / "changed-profile.yaml"
    changed_path.write_text(yaml.safe_dump(changed_data, sort_keys=False))
    changed = deployment_profile.load_deployment_profile(
        changed_path, workspace_root=workspace
    )

    assert changed.profile_id != original.profile_id
    assert changed.mapping_configuration_id == original.mapping_configuration_id


def test_odin_configs_use_a_clock_compatible_with_their_consumers():
    config_dir = Path(__file__).parents[1] / "config"
    for name in ("odin1_mapping.yaml", "odin1_odometry.yaml"):
        parsed = yaml.safe_load((config_dir / name).read_text(encoding="utf-8"))
        assert parsed["register_keys"]["use_host_ros_time"] == 0
        assert parsed["register_keys"]["tf_extra_publish_rate"] == 100

    localization = yaml.safe_load(
        (config_dir / "odin1_localization.yaml.in").read_text(encoding="utf-8")
    )
    assert localization["register_keys"]["use_host_ros_time"] == 1
    assert localization["register_keys"]["tf_extra_publish_rate"] == 100


def test_ground_plane_policy_is_effective_and_bound_to_mapping_identity(tmp_path):
    workspace, path = write_profile(tmp_path)
    profile = deployment_profile.load_deployment_profile(
        path, workspace_root=workspace
    )
    parameters = profile.octomap_overlay()["octomap_server"]["ros__parameters"]

    assert parameters["filter_ground_plane"] is False
    original = profile.mapping_configuration_id
    try:
        deployment_profile.OCTOMAP_POLICY["filter_ground_plane"] = True
        changed = deployment_profile.load_deployment_profile(
            path, workspace_root=workspace
        ).mapping_configuration_id
    finally:
        deployment_profile.OCTOMAP_POLICY["filter_ground_plane"] = False

    assert changed != original


@pytest.mark.parametrize(
    "free_threshold, occupied_threshold",
    [(-0.01, 0.65), (0.25, 1.01), (0.65, 0.65), (0.80, 0.65)],
)
def test_rejects_invalid_map_saver_thresholds(
    tmp_path, free_threshold, occupied_threshold
):
    data = profile_data()
    data["mapping"]["map_saver"] = {
        "free_threshold": free_threshold,
        "occupied_threshold": occupied_threshold,
    }
    workspace, path = write_profile(tmp_path, data)
    with pytest.raises(DeploymentProfileError, match="free_threshold"):
        deployment_profile.load_deployment_profile(path, workspace_root=workspace)


def test_seal_binds_artifacts_and_mapping_identity(tmp_path):
    workspace, path = write_profile(tmp_path)
    unbound = deployment_profile.load_deployment_profile(
        path, workspace_root=workspace
    )
    directory = write_map(workspace)
    output = directory / "deployment.yaml"
    deployment_profile.seal_deployment_profile(
        path, output, workspace_root=workspace
    )
    sealed = deployment_profile.load_deployment_profile(output, workspace_root=workspace)

    assert sealed.bound
    binding = sealed.data["map"]["binding"]
    assert binding["mapping_configuration_sha256"] == sealed.mapping_configuration_id
    assert deployment_profile.profile_summary(sealed, "localization")[
        "unbound_profile_id"
    ] == unbound.profile_id
    sealed.validate_mode("navigation")
    with pytest.raises(DeploymentProfileError, match="already sealed"):
        deployment_profile.seal_deployment_profile(
            output, workspace_root=workspace
        )


def test_concurrent_seal_never_overwrites_output(tmp_path):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    output = directory / "deployment.yaml"
    context = multiprocessing.get_context("fork")
    result_queue = context.Queue()
    processes = [
        context.Process(
            target=_seal_after_slow_write,
            args=(path, output, workspace, result_queue),
        )
        for _ in range(2)
    ]
    for process in processes:
        process.start()
    results = [result_queue.get(timeout=10) for _ in processes]
    for process in processes:
        process.join(timeout=10)
        assert process.exitcode == 0

    assert sorted(status for status, _message in results) == ["error", "ok"]
    error = next(message for status, message in results if status == "error")
    assert "sealed deployment output already exists" in error
    assert deployment_profile.load_deployment_profile(
        output, workspace_root=workspace
    ).bound


@pytest.mark.parametrize("artifact_name", deployment_profile.ARTIFACT_NAMES)
def test_seal_rejects_symbolic_link_map_artifact(tmp_path, artifact_name):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    artifact = directory / artifact_name
    backing = workspace / f"backing-{artifact_name.replace('.', '-')}"
    backing.write_bytes(artifact.read_bytes())
    artifact.unlink()
    artifact.symlink_to(backing)

    with pytest.raises(DeploymentProfileError, match="symbolic-link map artifact"):
        deployment_profile.seal_deployment_profile(
            path, directory / "deployment.yaml", workspace_root=workspace
        )


@pytest.mark.parametrize("artifact_name", deployment_profile.ARTIFACT_NAMES)
def test_bound_profile_rejects_symbolic_link_map_artifact(tmp_path, artifact_name):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    output = directory / "deployment.yaml"
    deployment_profile.seal_deployment_profile(
        path, output, workspace_root=workspace
    )
    artifact = directory / artifact_name
    backing = workspace / f"backing-{artifact_name.replace('.', '-')}"
    backing.write_bytes(artifact.read_bytes())
    artifact.unlink()
    artifact.symlink_to(backing)

    with pytest.raises(DeploymentProfileError, match="cannot be a symbolic link"):
        deployment_profile.load_deployment_profile(
            output, workspace_root=workspace
        )


@pytest.mark.parametrize(
    "metadata_key, invalid_value, message",
    [
        ("resolution", 0.05, "resolution does not match"),
        ("free_thresh", 0.20, "free_thresh does not match"),
        ("occupied_thresh", 0.70, "occupied_thresh does not match"),
        ("mode", "scale", "mode must be 'trinary'"),
        ("negate", True, "negate must be integer"),
        ("image", "other.pgm", "relative file nav2_map.pgm"),
    ],
)
def test_seal_rejects_invalid_nav2_metadata_without_writing_profile(
    tmp_path, metadata_key, invalid_value, message
):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    nav2_yaml = directory / "nav2_map.yaml"
    metadata = yaml.safe_load(nav2_yaml.read_text())
    metadata[metadata_key] = invalid_value
    nav2_yaml.write_text(yaml.safe_dump(metadata, sort_keys=False))
    output = directory / "deployment.yaml"

    with pytest.raises(DeploymentProfileError, match=message):
        deployment_profile.seal_deployment_profile(
            path, output, workspace_root=workspace
        )

    assert not output.exists()


@pytest.mark.parametrize(
    "raster",
    [
        b"P5\n20 20\n255\n" + bytes([254]) * 399,
        b"P5\n20 20\n255\n" + bytes([254]) * 401,
        b"not-a-pgm",
    ],
)
def test_seal_rejects_invalid_pgm_without_writing_profile(tmp_path, raster):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    (directory / "nav2_map.pgm").write_bytes(raster)
    output = directory / "deployment.yaml"

    with pytest.raises(DeploymentProfileError, match="PGM"):
        deployment_profile.seal_deployment_profile(
            path, output, workspace_root=workspace
        )

    assert not output.exists()


def test_mapping_change_invalidates_binding_but_nav2_change_does_not(tmp_path):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    output = directory / "deployment.yaml"
    deployment_profile.seal_deployment_profile(path, output, workspace_root=workspace)
    data = yaml.safe_load(output.read_text())
    data["nav2"]["cost_scaling_factor"] = 4.0
    output.write_text(yaml.safe_dump(data, sort_keys=False))
    deployment_profile.load_deployment_profile(output, workspace_root=workspace)
    data["mapping"]["voxel_size_m"] = 0.05
    output.write_text(yaml.safe_dump(data, sort_keys=False))
    with pytest.raises(DeploymentProfileError, match="configuration changed"):
        deployment_profile.load_deployment_profile(output, workspace_root=workspace)


def test_changed_map_artifact_is_rejected(tmp_path):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    output = directory / "deployment.yaml"
    deployment_profile.seal_deployment_profile(path, output, workspace_root=workspace)
    (directory / "odin_map.bin").write_bytes(b"changed")
    with pytest.raises(DeploymentProfileError, match="artifact changed"):
        deployment_profile.load_deployment_profile(output, workspace_root=workspace)


def test_goal_must_keep_padded_footprint_on_free_cells(tmp_path):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    output = directory / "deployment.yaml"
    deployment_profile.seal_deployment_profile(path, output, workspace_root=workspace)
    deployment_profile.set_goal(
        output, "objective", 0.0, 0.0, 0.0, workspace_root=workspace
    )
    loaded = deployment_profile.load_deployment_profile(output, workspace_root=workspace)
    assert loaded.data["mission"]["goals"]["objective"]["x_m"] == 0.0
    assert deployment_profile.list_goals(
        output, workspace_root=workspace
    ) == {"objective": {"x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0}}

    # Mark the center cell occupied, then rebind a clean input and test rejection.
    pixels = bytearray((directory / "nav2_map.pgm").read_bytes())
    pixels[-(10 * 20 + 10) - 1] = 0
    (directory / "nav2_map.pgm").write_bytes(pixels)
    # Update only the artifact digest to isolate the collision check.
    data = yaml.safe_load(output.read_text())
    data["map"]["binding"]["files"]["nav2_map.pgm"] = hashlib.sha256(pixels).hexdigest()
    output.write_text(yaml.safe_dump(data, sort_keys=False))
    with pytest.raises(DeploymentProfileError, match="non-free map cell"):
        deployment_profile.load_deployment_profile(output, workspace_root=workspace)


def test_goal_rejects_nav2_unknown_gray_cells(tmp_path):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    pgm = directory / "nav2_map.pgm"
    pgm.write_bytes(b"P5\n20 20\n255\n" + bytes([205]) * 400)
    output = directory / "deployment.yaml"
    deployment_profile.seal_deployment_profile(
        path, output, workspace_root=workspace
    )

    with pytest.raises(DeploymentProfileError, match="non-free map cell"):
        deployment_profile.set_goal(
            output, "red_home", 0.0, 0.0, 0.0, workspace_root=workspace
        )


@pytest.mark.parametrize("boundary_pixel", [0, 205])
def test_goal_rejects_occupied_or_unknown_cell_on_exact_footprint_boundary(
    tmp_path, boundary_pixel
):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    pgm = directory / "nav2_map.pgm"
    raster = bytearray(pgm.read_bytes())
    header_size = len(b"P5\n20 20\n255\n")
    cell_x = 12  # World x from 0.20 through 0.30 m.
    cell_y = 10  # World y from 0.00 through 0.10 m.
    row = 20 - 1 - cell_y
    raster[header_size + row * 20 + cell_x] = boundary_pixel
    pgm.write_bytes(raster)
    output = directory / "deployment.yaml"
    deployment_profile.seal_deployment_profile(
        path, output, workspace_root=workspace
    )

    # The padded footprint maximum is exactly x=0.20 m at this goal.
    with pytest.raises(DeploymentProfileError, match="non-free map cell"):
        deployment_profile.set_goal(
            output,
            "objective",
            0.0276,
            0.0,
            0.0,
            workspace_root=workspace,
        )


def test_concurrent_goal_updates_do_not_lose_an_update(tmp_path):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    output = directory / "deployment.yaml"
    deployment_profile.seal_deployment_profile(
        path, output, workspace_root=workspace
    )
    context = multiprocessing.get_context("fork")
    result_queue = context.Queue()
    processes = [
        context.Process(
            target=_set_goal_after_slow_load,
            args=(output, workspace, "red_home", -0.4, result_queue),
        ),
        context.Process(
            target=_set_goal_after_slow_load,
            args=(output, workspace, "blue_home", 0.4, result_queue),
        ),
    ]
    for process in processes:
        process.start()
    results = [result_queue.get(timeout=10) for _ in processes]
    for process in processes:
        process.join(timeout=10)
        assert process.exitcode == 0

    assert results == [None, None]
    assert set(
        deployment_profile.list_goals(output, workspace_root=workspace)
    ) == {"red_home", "blue_home"}


def test_mission_requires_declared_unique_safe_roles(tmp_path):
    data = profile_data()
    data["mission"]["required_goal_names"] = ["red_home", "red_home"]
    workspace, path = write_profile(tmp_path, data)
    with pytest.raises(DeploymentProfileError, match="duplicates"):
        deployment_profile.load_deployment_profile(path, workspace_root=workspace)

    data["mission"]["required_goal_names"] = ["Red Home"]
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    with pytest.raises(DeploymentProfileError, match="lowercase"):
        deployment_profile.load_deployment_profile(path, workspace_root=workspace)

    data = profile_data()
    data["mission"]["required_goal_names"] = ["red_home", "objective"]
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    with pytest.raises(DeploymentProfileError, match="red_home, blue_home, objective"):
        deployment_profile.load_deployment_profile(path, workspace_root=workspace)


def test_set_goal_rejects_undeclared_role(tmp_path):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    output = directory / "deployment.yaml"
    deployment_profile.seal_deployment_profile(path, output, workspace_root=workspace)
    with pytest.raises(DeploymentProfileError, match="not declared"):
        deployment_profile.set_goal(
            output, "patrol_left", 0.0, 0.0, 0.0, workspace_root=workspace
        )


def test_validate_mission_requires_all_alliance_goals(tmp_path):
    workspace, path = write_profile(tmp_path)
    directory = write_map(workspace)
    output = directory / "deployment.yaml"
    deployment_profile.seal_deployment_profile(path, output, workspace_root=workspace)
    with pytest.raises(DeploymentProfileError, match="red_home, blue_home, objective"):
        deployment_profile.validate_mission(output, workspace_root=workspace)

    for index, name in enumerate(("red_home", "blue_home", "objective")):
        deployment_profile.set_goal(
            output,
            name,
            -0.4 + 0.4 * index,
            0.0,
            0.0,
            workspace_root=workspace,
        )
    assert deployment_profile.validate_mission(
        output, workspace_root=workspace
    ) == ("red_home", "blue_home", "objective")
