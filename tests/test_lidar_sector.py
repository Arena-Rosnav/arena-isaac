from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import arena_robots
import numpy as np
import pytest

from isaac_utils.utils.lidar_sector import START_AZIMUTH_DEG, valid_azimuths

URDFS = sorted((Path(arena_robots.__file__).resolve().parents[1] / 'tests' / 'golden').glob('*.urdf'))


def _sectors() -> list[tuple[float, float]]:
    sectors = {(-math.pi, math.pi), (-math.pi / 2, 0.0), (0.0, math.pi / 2), (math.radians(20.0), math.radians(100.0))}
    for urdf in URDFS:
        for horizontal in ET.parse(urdf).getroot().iterfind('.//sensor//scan/horizontal'):
            sectors.add((float(horizontal.findtext('min_angle') or -math.pi), float(horizontal.findtext('max_angle') or math.pi)))
    return sorted(sectors)


def _fires(beam: float, valid: tuple[float, float]) -> bool:
    return valid[0] - 1e-6 <= (START_AZIMUTH_DEG - beam) % 360.0 <= valid[1] + 1e-6


@pytest.mark.parametrize('sector', _sectors())
def test_isaac_fires_every_beam_of_the_sector_and_no_other(sector: tuple[float, float]) -> None:
    valid = valid_azimuths(*sector)
    for beam in np.arange(-179.75, 180.0, 0.5):
        assert _fires(beam, valid) == (sector[0] <= math.radians(beam) <= sector[1]), beam


def test_a_front_sector_sees_the_front() -> None:
    assert valid_azimuths(-math.radians(135.0), math.radians(135.0)) == pytest.approx((45.0, 315.0))


def test_the_robots_sectors_are_read() -> None:
    if not URDFS:
        pytest.skip('arena_robots is installed without its golden URDFs')
    assert len(_sectors()) > 8
