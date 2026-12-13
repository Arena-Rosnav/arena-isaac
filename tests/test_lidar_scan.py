from __future__ import annotations

import math

import numpy as np
import pytest

from isaac_utils.utils.render_only import RETURNS_PER_BEAM, _Lidar, scan_ranges


def _lidar(samples: int = 5, range_min: float = 0.1, range_max: float = 10.0) -> _Lidar:
    return _Lidar('/l', None, '/scan', '/points', 'laser', 0.1, -math.pi / 2, math.pi / 2, samples, range_min, range_max, None)


def _ranges(azimuth: list[float], elevation: list[float], distance: list[float], lidar: _Lidar | None = None) -> np.ndarray:
    return scan_ranges(np.array(azimuth), np.array(elevation), np.array(distance), lidar or _lidar())


def test_each_return_lands_on_the_beam_nearest_its_azimuth() -> None:
    assert _ranges([-90.0, 1.0, 89.0], [0.0, 0.0, 0.0], [1.0, 2.0, 3.0]).tolist() == pytest.approx([1.0, math.inf, 2.0, math.inf, 3.0])


def test_a_beam_reads_the_median_of_its_returns() -> None:
    assert _ranges([0.0, 0.5, -0.5], [0.0, 0.0, 0.0], [4.0, 2.5, 3.0])[2] == pytest.approx(3.0)


def test_a_dense_scan_is_thinned_to_the_per_beam_budget() -> None:
    count = 5 * RETURNS_PER_BEAM * 4
    ranges = _ranges(list(np.linspace(-90.0, 90.0, count)), [0.0] * count, list(np.linspace(1.0, 2.0, count)))
    assert np.isfinite(ranges).all()
    assert np.all(np.diff(ranges) > 0)


def test_returns_off_the_scan_plane_are_dropped() -> None:
    assert _ranges([0.0, 0.0], [0.0, 3.0], [4.0, 1.0])[2] == pytest.approx(4.0)


def test_returns_outside_the_fan_are_dropped() -> None:
    assert np.isinf(_ranges([120.0, -150.0], [0.0, 0.0], [1.0, 1.0])).all()


def test_returns_below_the_minimum_range_read_negative_infinity() -> None:
    assert _ranges([0.0], [0.0], [0.05])[2] == -math.inf


def test_an_empty_scan_reads_infinity_on_every_beam() -> None:
    assert np.isposinf(_ranges([], [], [])).all()
