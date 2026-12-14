"""An eye camera is pulled out of the collider in front of it and its near plane shortened to the room around it."""

from __future__ import annotations

import math

import pytest

from isaac_utils.utils.clearance import GAP_M, MIN_NEAR_M, PIVOT_BACK_M, clear_near, free_radius, heading, near_reach, pulled_eye

WALL_X = 1.0


def wall_raycast(origin: tuple[float, float, float], direction: tuple[float, float, float], distance: float) -> float | None:
    """A wall filling the half space x >= WALL_X."""
    if direction[0] <= 0.0:
        return None
    hit = (WALL_X - origin[0]) / direction[0]
    return hit if 0.0 <= hit <= distance else None


def wall_overlaps(center: tuple[float, float, float], radius: float) -> bool:
    return center[0] + radius >= WALL_X


def yaw(angle: float) -> tuple[float, float, float, float]:
    return (math.cos(angle / 2), 0.0, 0.0, math.sin(angle / 2))


def test_heading_is_the_horizontal_forward_of_a_pitched_head():
    pitched_down = (math.cos(0.3), 0.0, math.sin(0.3), 0.0)
    assert heading(pitched_down) == pytest.approx((1.0, 0.0, 0.0))
    assert heading(yaw(math.pi / 2)) == pytest.approx((0.0, 1.0, 0.0))


def test_heading_is_none_looking_straight_down():
    assert heading((math.cos(math.pi / 4), 0.0, math.sin(math.pi / 4), 0.0)) is None


def test_an_eye_inside_a_wall_moves_back_in_front_of_it():
    eye = pulled_eye((WALL_X + 0.1, 0.0, 1.5), (1.0, 0.0, 0.0), wall_raycast)
    assert eye == pytest.approx((WALL_X - GAP_M, 0.0, 1.5))


def test_an_eye_clear_of_walls_stays_put():
    assert pulled_eye((0.2, 0.0, 1.5), (1.0, 0.0, 0.0), wall_raycast) == (0.2, 0.0, 1.5)


def test_an_eye_deep_in_a_wall_moves_back_no_further_than_its_pivot():
    eye = pulled_eye((WALL_X - GAP_M + PIVOT_BACK_M, 0.0, 1.5), (1.0, 0.0, 0.0), wall_raycast)
    assert eye == pytest.approx((WALL_X - GAP_M, 0.0, 1.5))


def test_the_free_radius_is_the_distance_to_the_wall():
    assert free_radius((0.7, 0.0, 1.5), 1.0, wall_overlaps) == pytest.approx(0.3, abs=0.01)
    assert free_radius((-1.0, 0.0, 1.5), 1.0, wall_overlaps) == 1.0


def test_the_near_plane_shrinks_to_fit_the_free_radius():
    reach = near_reach(math.radians(110.0))
    assert reach == pytest.approx(math.sqrt(1.0 + 2.0 * math.tan(math.radians(55.0)) ** 2))
    assert clear_near(0.35, 2.0, reach) == 0.35
    assert clear_near(0.35, 0.3, reach) == pytest.approx(0.3 / reach)
    assert clear_near(0.35, 0.0, reach) == MIN_NEAR_M
