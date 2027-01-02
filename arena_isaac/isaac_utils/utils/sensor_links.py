"""Links the URDF importer would merge with their only visual."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Collection


def part_sensor_visuals(root: ET.Element, sensor_types: Collection[str]) -> None:
    """Move the visuals of every link that carries a sensor of `sensor_types` and nothing but visuals to a fixed child link, so that the link keeps its own pose."""
    parents = {parent.attrib.get('link') for joint in root.findall('joint') for parent in joint.findall('parent')}
    carriers = {gazebo.attrib.get('reference') for gazebo in root.findall('gazebo') if any(sensor.attrib.get('type') in sensor_types for sensor in gazebo.findall('sensor'))}
    for link in root.findall('link'):
        name = link.attrib.get('name')
        visuals = link.findall('visual')
        if name is None or name not in carriers or name in parents or not visuals or link.find('inertial') is not None or link.find('collision') is not None:
            continue
        child = ET.SubElement(root, 'link', {'name': f'{name}_visual'})
        for visual in visuals:
            link.remove(visual)
            child.append(visual)
        joint = ET.SubElement(root, 'joint', {'name': f'{name}_visual_joint', 'type': 'fixed'})
        ET.SubElement(joint, 'parent', {'link': name})
        ET.SubElement(joint, 'child', {'link': f'{name}_visual'})


__all__ = ['part_sensor_visuals']
