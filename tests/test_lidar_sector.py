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


@pytest.mark.parametrize('sector', _sectors())
def test_a_scan_covers_the_sector_of_the_urdf(sector: tuple[float, float]) -> None:
    start, end, step = scan_sector(*sector, 459)
    assert (math.radians(start), math.radians(end)) == pytest.approx(sector)
    assert start + 459 * step == pytest.approx(end)


def test_a_scan_covers_a_full_circle_at_most() -> None:
    start, end, _ = scan_sector(-math.pi, 3.5, 640)
    assert end - start == pytest.approx(360.0)


def test_the_robots_sectors_are_read() -> None:
    if not URDFS:
        pytest.skip('arena_robots is installed without its golden URDFs')
    assert len(_sectors()) > 8
