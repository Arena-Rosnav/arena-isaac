from __future__ import annotations

import math

START_AZIMUTH_DEG = 180.0


def scan_sector(min_angle: float, max_angle: float, samples: int) -> tuple[float, float, float]:
    """First angle, last angle and step in degrees of `samples` beams over the URDF sector `min_angle` to `max_angle` (rad), a full circle ends one step before its start."""
    start = math.degrees(min_angle)
    if max_angle - min_angle >= 2.0 * math.pi - 0.01:
        return start, start + 360.0, 360.0 / samples
    end = math.degrees(max_angle)
    return start, end, (end - start) / max(samples - 1, 1)
