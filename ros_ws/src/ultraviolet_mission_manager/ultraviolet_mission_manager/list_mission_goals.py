#!/usr/bin/env python3
"""Reject use of the retired separate mission-goal reader."""

from typing import NoReturn
from typing import Sequence

from ultraviolet_mission_manager.mission_profile import RETIRED_MESSAGE


def main(args: Sequence[str] | None = None) -> NoReturn:
    """Point old callers to the deployment-profile workflow."""
    del args
    raise SystemExit(RETIRED_MESSAGE)


if __name__ == "__main__":
    main()
