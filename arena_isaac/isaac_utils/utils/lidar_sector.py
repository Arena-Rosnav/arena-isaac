from __future__ import annotations

import math

START_AZIMUTH_DEG = 180.0


def scan_sector(min_angle: float, max_angle: float, samples: int) -> tuple[float, float, float]:
    """First angle, last angle and step in degrees of a scan over the URDF sector `min_angle` to `max_angle` (rad), a full circle at most."""
    start = math.degrees(min_angle)
    end = min(math.degrees(max_angle), start + 360.0)
    return start, end, (end - start) / samples
