from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import arena_robots
import pytest

from isaac_utils.utils.lidar_sector import scan_sector

URDFS = sorted((Path(arena_robots.__file__).resolve().parents[1] / 'tests' / 'golden').glob('*.urdf'))


def _sectors() -> list[tuple[float, float]]:
    sectors = {(-math.pi, math.pi), (-math.pi / 2, 0.0), (0.0, math.pi / 2), (math.radians(20.0), math.radians(100.0))}
    for urdf in URDFS:
        for horizontal in ET.parse(urdf).getroot().iterfind('.//sensor//scan/horizontal'):
            sectors.add((float(horizontal.findtext('min_angle') or -math.pi), float(horizontal.findtext('max_angle') or math.pi)))
    return sorted(sectors)


@pytest.mark.parametrize('sector', [sector for sector in _sectors() if sector[1] - sector[0] < 6.27])
def test_a_scan_ends_on_the_last_angle_of_the_urdf(sector: tuple[float, float]) -> None:
    start, end, step = scan_sector(*sector, 401)
    assert (math.radians(start), math.radians(end)) == pytest.approx(sector)
    assert start + 400 * step == pytest.approx(end)


@pytest.mark.parametrize('sector', [(-math.pi, math.pi), (-3.14159, 3.14159), (-math.pi, 3.5)])
def test_a_full_circle_ends_one_step_before_its_start(sector: tuple[float, float]) -> None:
    start, end, step = scan_sector(*sector, 640)
    assert end - start == pytest.approx(360.0)
    assert 640 * step == pytest.approx(360.0)


def test_the_robots_sectors_are_read() -> None:
    if not URDFS:
        pytest.skip('arena_robots is installed without its golden URDFs')
    assert len(_sectors()) > 8
