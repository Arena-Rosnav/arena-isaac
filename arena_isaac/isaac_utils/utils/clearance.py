"""Keeps a camera riding a tracked entity's origin, a pedestrian's eyes, out of the colliders around it."""

from __future__ import annotations

import math
from collections.abc import Callable

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]  # w, x, y, z

PIVOT_BACK_M = 0.4  # the eye is pulled toward this point behind it along its horizontal heading
GAP_M = 0.05  # kept between a pulled eye and the collider it met
MIN_NEAR_M = 0.02
SEARCH_STEPS = 7

Raycast = Callable[[Vec3, Vec3, float], "float | None"]
Overlaps = Callable[[Vec3, float], bool]


def heading(orientation: Quat) -> Vec3 | None:
    """The horizontal unit forward of a body orientation, None when it looks straight up or down."""
    w, x, y, z = orientation
    fx, fy = 1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z)
    length = math.hypot(fx, fy)
    return (fx / length, fy / length, 0.0) if length > 1e-6 else None


def pulled_eye(eye: Vec3, forward: Vec3, raycast: Raycast) -> Vec3:
    """The eye moved back toward the pivot behind it until the first collider on that segment lies in front of it."""
    pivot = (eye[0] - forward[0] * PIVOT_BACK_M, eye[1] - forward[1] * PIVOT_BACK_M, eye[2] - forward[2] * PIVOT_BACK_M)
    hit = raycast(pivot, forward, PIVOT_BACK_M)
    if hit is None:
        return eye
    along = max(hit - GAP_M, 0.0)
    return (pivot[0] + forward[0] * along, pivot[1] + forward[1] * along, pivot[2] + forward[2] * along)


def near_reach(hfov: float) -> float:
    """Distance from the eye to a corner of the near plane per meter of near clip, the vertical fov taken as wide as the horizontal."""
    tan_half = math.tan(hfov / 2.0)
    return math.sqrt(1.0 + 2.0 * tan_half * tan_half)


def free_radius(eye: Vec3, limit: float, overlaps: Overlaps) -> float:
    """The radius around the eye that reaches no collider, searched up to `limit`."""
    if not overlaps(eye, limit):
        return limit
    lo, hi = 0.0, limit
    for _ in range(SEARCH_STEPS):
        mid = (lo + hi) / 2.0
        if overlaps(eye, mid):
            hi = mid
        else:
            lo = mid
    return lo


def clear_near(clip_near: float, free: float, reach: float) -> float:
    """The near clip whose whole plane stays inside the free radius, never above the one asked for."""
    if free >= clip_near * reach:
        return clip_near
    return max(free / reach, MIN_NEAR_M)
