from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import arena_robots
import pytest
from arena_robots.Robot import RobotIdentifier
from arena_robots.served_urdf import canonical

from isaac_utils.utils.lidar_sector import scan_sector

ROBOTS = sorted(path.parent.name for path in Path(arena_robots.ARENA_ROBOTS_DIR).glob('robots/*/assembly.yaml') if path.parent.name != 'fr3')


@pytest.mark.parametrize('sector', [(-math.pi / 2, 0.0), (0.0, math.pi / 2), (math.radians(20.0), math.radians(100.0))])
def test_a_scan_ends_on_the_last_angle_of_the_urdf(sector: tuple[float, float]) -> None:
    start, end, step = scan_sector(*sector, 401)
    assert (math.radians(start), math.radians(end)) == pytest.approx(sector)
    assert start + 400 * step == pytest.approx(end)


@pytest.mark.parametrize('robot', ROBOTS)
def test_every_scan_of_every_robot_ends_on_its_last_angle(robot: str) -> None:
    for horizontal in ET.fromstring(canonical(RobotIdentifier(robot).resolve_sync(), {}, contact=False)).iterfind('.//sensor//scan/horizontal'):
        sector = (float(horizontal.findtext('min_angle') or -math.pi), float(horizontal.findtext('max_angle') or math.pi))
        if sector[1] - sector[0] < 6.27:
            test_a_scan_ends_on_the_last_angle_of_the_urdf(sector)


@pytest.mark.parametrize('sector', [(-math.pi, math.pi), (-3.14159, 3.14159), (-math.pi, 3.5)])
def test_a_full_circle_ends_one_step_before_its_start(sector: tuple[float, float]) -> None:
    start, end, step = scan_sector(*sector, 640)
    assert end - start == pytest.approx(360.0)
    assert 640 * step == pytest.approx(360.0)
