"""Texture coordinates of boxes and planes, in meters."""

import numpy as np

_ACROSS_UP = ((1, 2), (0, 2), (0, 1))


def in_meters(points: np.ndarray, corners: np.ndarray, counts: np.ndarray, size: tuple[float, float, float], underside: bool = False) -> np.ndarray:
    """The coordinates of every face corner of a box or plane scaled to `size`, from the upper left corner of its face, as seen from below with `underside`."""
    low, high = points.min(axis=0), points.max(axis=0)
    extent = np.where(high > low, high - low, 1.0)
    placed = (points[corners] - low) / extent
    coordinates = np.empty((len(corners), 2))
    for face in np.split(np.arange(len(corners)), np.cumsum(counts)[:-1]):
        across, up = _ACROSS_UP[int(np.argmin(np.ptp(placed[face], axis=0)))]
        height = 1.0 - placed[face, up] if underside else placed[face, up]
        coordinates[face, 0] = placed[face, across] * size[across]
        coordinates[face, 1] = (height - 1.0) * size[up]
    return coordinates
