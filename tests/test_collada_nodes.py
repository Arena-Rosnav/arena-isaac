from __future__ import annotations

from pathlib import Path

import collada
import numpy as np
import pytest

from isaac_utils.utils.collada_nodes import flatten_nodes

GEOMETRY = '<instance_geometry url="#part"/>'
NESTED = f'<node id="a"><matrix>0.001 0 0 0 0 0 -0.001 0 0 0.001 0 0 0 0 0 1</matrix><node id="b"><translate>0 0 50</translate><rotate>0 1 0 90</rotate><scale>10 10 10</scale>{GEOMETRY}</node></node>'
TWICE = f'<node id="a"><rotate>0 0 1 90</rotate>{GEOMETRY}<node id="b"><translate>1 0 0</translate>{GEOMETRY}</node></node>'
INSTANCED = '<node id="a"><instance_node url="#kept"/></node>'
PLAIN = f'<node id="a"><rotate>0 0 1 90</rotate><node id="b">{GEOMETRY}</node></node>'


def _dae(folder: Path, nodes: str) -> Path:
    (folder / 'paint.png').write_bytes(b'')
    path = folder / 'part.dae'
    path.write_text(
        f"""<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
        <asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
        <library_images><image id="paint"><init_from>paint.png</init_from></image></library_images>
        <library_geometries><geometry id="part"><mesh>
          <source id="p"><float_array id="f" count="9">0 0 0 1 0 0 0 2 3</float_array><technique_common>
            <accessor source="#f" count="3" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor>
          </technique_common></source>
          <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
          <triangles count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
        </mesh></geometry></library_geometries>
        <library_nodes><node id="kept"><translate>0 0 5</translate>{GEOMETRY}</node></library_nodes>
        <library_visual_scenes><visual_scene id="scene">{nodes}</visual_scene></library_visual_scenes>
        <scene><instance_visual_scene url="#scene"/></scene>
        </COLLADA>"""
    )
    return path


def _corners(path: Path) -> np.ndarray:
    return np.concatenate([part.vertex[part.vertex_index].reshape(-1, 3) for shown in collada.Collada(str(path)).scene.objects('geometry') for part in shown.primitives()])


@pytest.mark.parametrize('nodes', [NESTED, TWICE, INSTANCED])
def test_a_mesh_below_nested_nodes_keeps_its_place_on_nodes_of_its_own(tmp_path: Path, nodes: str) -> None:
    source = _dae(tmp_path, nodes)
    flat = flatten_nodes(source, tmp_path)
    assert flat != source
    assert flat.name == source.name
    np.testing.assert_allclose(_corners(flat), _corners(source), atol=1e-5)
    model = collada.Collada(str(flat))
    assert all(isinstance(child, collada.scene.GeometryNode) for node in model.scene.nodes for child in node.children)
    assert Path(model.images[0].path) == (tmp_path / 'paint.png').resolve()


def test_a_mesh_the_importer_places_right_stays_as_it_is(tmp_path: Path) -> None:
    source = _dae(tmp_path, PLAIN)
    assert flatten_nodes(source, tmp_path) == source


def test_a_mesh_that_is_no_xml_stays_as_it_is(tmp_path: Path) -> None:
    source = tmp_path / 'part.dae'
    source.write_text('<node id="a">')
    assert flatten_nodes(source, tmp_path) == source


def test_a_mesh_that_is_missing_stays_as_it_is(tmp_path: Path) -> None:
    source = tmp_path / 'gone.dae'
    assert flatten_nodes(source, tmp_path) == source
