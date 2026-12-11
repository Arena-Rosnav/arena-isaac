"""Contract test: a registered standing pose is returned for its articulation, trailing slashes aside, until it is unregistered."""

from __future__ import annotations

from isaac_utils.utils import standing

ARTICULATION = "/World/env_0/Robots/g1/pelvis"


def test_registered_pose_is_returned_for_its_articulation_until_unregistered() -> None:
    positions = {"left_knee_joint": 0.3, "left_hip_pitch_joint": -0.1}
    standing.register(f"{ARTICULATION}/", positions)
    try:
        assert standing.pose(ARTICULATION) == positions
        assert standing.pose("/World/env_0/Robots/jackal/base_link") is None
    finally:
        standing.unregister(ARTICULATION)
    assert standing.pose(ARTICULATION) is None


def test_a_returned_pose_does_not_change_the_registered_one() -> None:
    positions = {"left_knee_joint": 0.3}
    standing.register(ARTICULATION, positions)
    try:
        returned = standing.pose(ARTICULATION)
        assert returned is not None
        returned["left_knee_joint"] = 1.0
        assert standing.pose(ARTICULATION) == positions
    finally:
        standing.unregister(ARTICULATION)
