"""Read legacy mission profiles and reject writes to the retired format."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import math
from pathlib import Path
import re
from typing import Any
from typing import Mapping
from typing import NoReturn

import yaml


PROFILE_FILENAME = "mission_goals.yaml"
PROFILE_VERSION = 1
MAP_FRAME = "map"
GOAL_NAME_PATTERN = re.compile(r"^[a-z0-9][a-z0-9_-]{0,63}$")
RETIRED_MESSAGE = (
    "The separate mission_goals.yaml workflow is retired. Use "
    "./scripts/set-mission-goal.sh with a sealed deployment.yaml profile."
)


class MissionProfileError(ValueError):
    """Report an invalid map, goal, or mission profile."""


@dataclass(frozen=True)
class MapIdentity:
    """Identify the two files that define one Nav2 occupancy map."""

    name: str
    frame: str
    sha256: str
    directory: Path
    yaml_path: Path
    image_path: Path


@dataclass(frozen=True)
class MissionGoal:
    """Store one planar pose in the Nav2 map frame."""

    x: float
    y: float
    yaw: float

    def __post_init__(self) -> None:
        values = (self.x, self.y, self.yaw)
        if not all(math.isfinite(value) for value in values):
            raise MissionProfileError("goal coordinates must be finite")

    def as_dict(self) -> dict[str, float]:
        """Convert the goal to its stable YAML representation."""
        return {"x": self.x, "y": self.y, "yaw": self.yaw}


def validate_goal_name(name: str) -> str:
    """Return a safe goal name or reject it."""
    if not isinstance(name, str) or not GOAL_NAME_PATTERN.fullmatch(name):
        raise MissionProfileError(
            "goal name must use 1 to 64 lowercase letters, numbers, "
            "hyphens, or underscores"
        )
    return name


def _load_yaml_mapping(path: Path, label: str) -> Mapping[str, Any]:
    try:
        value = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise MissionProfileError(f"cannot read {label}: {error}") from error
    if not isinstance(value, Mapping):
        raise MissionProfileError(f"{label} must contain a YAML mapping")
    return value


def inspect_nav2_map(map_directory: Path | str) -> MapIdentity:
    """Validate one self-contained Nav2 map and calculate its identity."""
    directory = Path(map_directory).expanduser().resolve()
    if not directory.is_dir():
        raise MissionProfileError(f"map directory does not exist: {directory}")

    yaml_path = directory / "nav2_map.yaml"
    if not yaml_path.is_file():
        raise MissionProfileError(f"map YAML does not exist: {yaml_path}")

    map_yaml = _load_yaml_mapping(yaml_path, "nav2_map.yaml")
    image_value = map_yaml.get("image")
    if not isinstance(image_value, str) or not image_value.strip():
        raise MissionProfileError("nav2_map.yaml must name its image file")

    unresolved_image = Path(image_value)
    if unresolved_image.is_absolute():
        image_path = unresolved_image.resolve()
    else:
        image_path = (directory / unresolved_image).resolve()
    try:
        image_path.relative_to(directory)
    except ValueError as error:
        raise MissionProfileError(
            "nav2_map.yaml image must stay inside the map directory"
        ) from error
    if image_path.suffix.lower() != ".pgm" or not image_path.is_file():
        raise MissionProfileError(
            f"referenced PGM image does not exist: {image_path}"
        )

    try:
        yaml_bytes = yaml_path.read_bytes()
        image_bytes = image_path.read_bytes()
    except OSError as error:
        raise MissionProfileError(f"cannot read Nav2 map files: {error}") from error
    if image_bytes[:2] not in {b"P2", b"P5"}:
        raise MissionProfileError(f"map image is not a PGM file: {image_path}")

    digest = hashlib.sha256(yaml_bytes + image_bytes).hexdigest()
    return MapIdentity(
        name=directory.name,
        frame=MAP_FRAME,
        sha256=digest,
        directory=directory,
        yaml_path=yaml_path,
        image_path=image_path,
    )


def _number(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise MissionProfileError(f"{label} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise MissionProfileError(f"{label} must be finite")
    return result


def _validate_goal_mapping(name: Any, value: Any) -> MissionGoal:
    goal_name = validate_goal_name(name)
    if not isinstance(value, Mapping):
        raise MissionProfileError(f"goal '{goal_name}' must be a YAML mapping")
    if set(value) != {"x", "y", "yaw"}:
        raise MissionProfileError(
            f"goal '{goal_name}' must contain only x, y, and yaw"
        )
    return MissionGoal(
        x=_number(value["x"], f"goal '{goal_name}' x"),
        y=_number(value["y"], f"goal '{goal_name}' y"),
        yaw=_number(value["yaw"], f"goal '{goal_name}' yaw"),
    )


def _validate_profile(
    profile: Mapping[str, Any], identity: MapIdentity
) -> dict[str, Any]:
    if set(profile) != {"schema_version", "map", "goals"}:
        raise MissionProfileError(
            "mission profile must contain only schema_version, map, and goals"
        )
    if profile.get("schema_version") != PROFILE_VERSION:
        raise MissionProfileError(
            f"mission profile schema_version must be {PROFILE_VERSION}"
        )

    map_value = profile.get("map")
    if not isinstance(map_value, Mapping):
        raise MissionProfileError("mission profile map must be a YAML mapping")
    expected_map = {
        "name": identity.name,
        "frame": identity.frame,
        "sha256": identity.sha256,
    }
    if dict(map_value) != expected_map:
        raise MissionProfileError(
            "mission profile does not match the current Nav2 map; "
            "remove or rename it before defining goals for the changed map"
        )

    goals_value = profile.get("goals")
    if not isinstance(goals_value, Mapping):
        raise MissionProfileError("mission profile goals must be a YAML mapping")
    goals = {
        validate_goal_name(name): _validate_goal_mapping(name, value).as_dict()
        for name, value in goals_value.items()
    }
    return {
        "schema_version": PROFILE_VERSION,
        "map": expected_map,
        "goals": goals,
    }


def load_mission_profile(map_directory: Path | str) -> dict[str, Any]:
    """Load a profile only when it still matches its Nav2 map files."""
    identity = inspect_nav2_map(map_directory)
    profile_path = identity.directory / PROFILE_FILENAME
    if not profile_path.is_file():
        raise MissionProfileError(f"mission profile does not exist: {profile_path}")
    profile = _load_yaml_mapping(profile_path, PROFILE_FILENAME)
    return _validate_profile(profile, identity)


def set_mission_goal(
    map_directory: Path | str,
    goal_name: str,
    goal: MissionGoal,
) -> NoReturn:
    """Reject writes through the retired separate mission-goal workflow."""
    del map_directory, goal_name, goal
    raise MissionProfileError(RETIRED_MESSAGE)
