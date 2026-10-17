from types import SimpleNamespace

import pytest

from foxglove_nav_goal import valid_goal


def pose(frame="map", values=None):
    values = values or (1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame),
        pose=SimpleNamespace(
            position=SimpleNamespace(x=values[0], y=values[1], z=values[2]),
            orientation=SimpleNamespace(
                x=values[3], y=values[4], z=values[5], w=values[6]
            ),
        ),
    )


def test_accepts_finite_normalized_map_goal():
    assert valid_goal(pose())


@pytest.mark.parametrize(
    "candidate",
    [
        pose(frame="odom"),
        pose(values=(float("nan"), 2.0, 0.0, 0.0, 0.0, 0.0, 1.0)),
        pose(values=(1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.5)),
    ],
)
def test_rejects_unsafe_goal(candidate):
    assert not valid_goal(candidate)
