from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import arena_robots
import pytest

from isaac_utils.utils.render_only import SENSOR_TYPES
from isaac_utils.utils.sensor_links import part_sensor_visuals

URDFS = sorted((Path(arena_robots.__file__).resolve().parents[1] / 'tests' / 'golden').glob('*_default.urdf'))
PARTED = {'boxer_default': {'front_laser', 'rear_sensor'}}


@pytest.mark.parametrize('urdf', URDFS, ids=lambda urdf: urdf.stem)
def test_only_a_sensor_link_that_is_nothing_but_a_visual_is_parted(urdf: Path) -> None:
    root = ET.parse(urdf).getroot()
    before = ET.tostring(root)
    links = {link.attrib['name']: [ET.tostring(visual) for visual in link.findall('visual')] for link in root.findall('link')}
    part_sensor_visuals(root, SENSOR_TYPES)
    if urdf.stem not in PARTED:
        assert ET.tostring(root) == before
        return
    after = {link.attrib['name']: [ET.tostring(visual) for visual in link.findall('visual')] for link in root.findall('link')}
    assert set(after) - set(links) == {f'{name}_visual' for name in PARTED[urdf.stem]}
    for name in PARTED[urdf.stem]:
        assert after[name] == []
        assert after[f'{name}_visual'] == links[name]
        joint = root.find(f"joint[@name='{name}_visual_joint']")
        assert joint is not None
        assert joint.attrib['type'] == 'fixed'
        assert joint.find('origin') is None
