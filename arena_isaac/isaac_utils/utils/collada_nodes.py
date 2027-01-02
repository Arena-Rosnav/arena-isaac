"""Collada meshes the URDF importer would place wrongly."""

from __future__ import annotations

import copy
import tempfile
import xml.etree.ElementTree as ET
from collections.abc import Iterator, Mapping
from pathlib import Path

_TRANSFORMS = ('matrix', 'translate', 'rotate', 'scale', 'lookat', 'skew')


def _name(element: ET.Element) -> str:
    return element.tag.rsplit('}', 1)[-1]


def _shown(node: ET.Element, above: list[list[ET.Element]], nodes: Mapping[str | None, ET.Element]) -> Iterator[tuple[ET.Element, list[list[ET.Element]]]]:
    """Every geometry instance at or below `node` with the transforms of each node it hangs on, outermost first."""
    own = [element for element in node if _name(element) in _TRANSFORMS]
    chain = [*above, own] if own else above
    for element in node:
        if _name(element) == 'node':
            yield from _shown(element, chain, nodes)
        elif _name(element) == 'instance_node':
            target = nodes.get(element.attrib['url'].removeprefix('#'))
            if target is not None:
                yield from _shown(target, chain, nodes)
        elif _name(element) == 'instance_geometry':
            yield element, chain


def flatten_nodes(source: Path, folder: Path) -> Path:
    """`source`, or a copy below `folder` with one node per shown geometry when nodes with transforms are nested, which the importer multiplies child first, or instanced, which it leaves out."""
    try:
        root = ET.parse(source).getroot()
    except (OSError, ET.ParseError):
        return source
    nodes = {element.get('id'): element for element in root.iter() if _name(element) == 'node'}
    scenes = {scene: [shown for node in scene if _name(node) == 'node' for shown in _shown(node, [], nodes)] for scene in root.iter() if _name(scene) == 'visual_scene'}
    instanced = any(_name(element) == 'instance_node' for element in root.iter())
    if not instanced and all(len(chain) < 2 for shown in scenes.values() for _, chain in shown):
        return source
    for scene, shown in scenes.items():
        space = scene.tag.removesuffix('visual_scene')
        for node in [element for element in scene if _name(element) == 'node']:
            scene.remove(node)
        for index, (geometry, chain) in enumerate(shown):
            flat = ET.Element(f'{space}node', {'id': f'flat_{index}', 'name': f'flat_{index}'})
            flat.extend(copy.deepcopy(transform) for transforms in chain for transform in transforms)
            flat.append(copy.deepcopy(geometry))
            scene.insert(index, flat)
    for picture in (element for element in root.iter() if _name(element) == 'init_from'):
        path = source.resolve().parent / (picture.text or '').strip()
        if path.is_file():
            picture.text = str(path.resolve())
    target = Path(tempfile.mkdtemp(dir=folder)) / source.name
    ET.ElementTree(root).write(target, encoding='utf-8', xml_declaration=True)
    return target


__all__ = ['flatten_nodes']
