from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import arena_robots
import pytest
from arena_robots.Robot import RobotIdentifier
from arena_robots.served_urdf import canonical

from isaac_utils.utils.render_only import SENSOR_TYPES
from isaac_utils.utils.sensor_links import part_sensor_visuals

ROBOTS = sorted(path.parent.name for path in Path(arena_robots.ARENA_ROBOTS_DIR).glob('robots/*/assembly.yaml') if path.parent.name != 'fr3')
PARTED = {'boxer': {'front_laser', 'rear_sensor'}}


@pytest.mark.parametrize('robot', ROBOTS)
def test_only_a_sensor_link_that_is_nothing_but_a_visual_is_parted(robot: str) -> None:
    root = ET.fromstring(canonical(RobotIdentifier(robot).resolve_sync(), {}, contact=False))
    before = ET.tostring(root)
    links = {link.attrib['name']: [ET.tostring(visual) for visual in link.findall('visual')] for link in root.findall('link')}
    part_sensor_visuals(root, SENSOR_TYPES)
    if robot not in PARTED:
        assert ET.tostring(root) == before
        return
    after = {link.attrib['name']: [ET.tostring(visual) for visual in link.findall('visual')] for link in root.findall('link')}
    assert set(after) - set(links) == {f'{name}_visual' for name in PARTED[robot]}
    for name in PARTED[robot]:
        assert after[name] == []
        assert after[f'{name}_visual'] == links[name]
        joint = root.find(f"joint[@name='{name}_visual_joint']")
        assert joint is not None
        assert joint.attrib['type'] == 'fixed'
        assert joint.find('origin') is None
