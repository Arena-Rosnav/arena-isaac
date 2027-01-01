from __future__ import annotations

import math

START_AZIMUTH_DEG = 180.0


def valid_azimuths(min_angle: float, max_angle: float) -> tuple[float, float]:
    """The sector from `min_angle` to `max_angle` (rad, counterclockwise from the front) in Isaac's azimuths, degrees clockwise from START_AZIMUTH_DEG."""
    if max_angle - min_angle >= 2.0 * math.pi - 1e-6:
        return 0.0, 360.0
    return START_AZIMUTH_DEG - math.degrees(max_angle), START_AZIMUTH_DEG - math.degrees(min_angle)
