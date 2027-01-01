"""A generated file is written once per content, also when several writers ask for it at once."""

import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest

from isaac_utils.utils import generated


@pytest.fixture(autouse=True)
def _tempdir(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(tempfile, 'tempdir', str(tmp_path))


def test_the_same_content_is_one_file() -> None:
    first = generated.store('mdl 1.4;', 'Plaster_Wall.mdl')
    written = first.stat().st_mtime_ns
    assert generated.store('mdl 1.4;', 'Plaster_Wall.mdl') == first
    assert first.stat().st_mtime_ns == written
    assert (first.suffix, first.read_text()) == ('.mdl', 'mdl 1.4;')


def test_every_launch_reads_the_same_file(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    paths = {generated.store('mdl 1.4;', 'Plaster_Wall.mdl')}
    for launch in ('arena-launch-a', 'arena-launch-b'):
        (tmp_path / launch).mkdir()
        monkeypatch.setattr(tempfile, 'tempdir', str(tmp_path / launch))
        paths.add(generated.store('mdl 1.4;', 'Plaster_Wall.mdl'))
    (path,) = paths
    assert path.parent == tmp_path / 'isaac_generated'


def test_changed_content_is_another_file() -> None:
    first = generated.store('a', 'Plaster_Wall.mdl')
    second = generated.store('b', 'Plaster_Wall.mdl')
    assert (first.read_text(), second.read_text()) == ('a', 'b')


def test_writers_at_once_leave_one_complete_file() -> None:
    content = 'x' * 200_000
    with ThreadPoolExecutor(16) as pool:
        paths = set(pool.map(lambda _: generated.store(content, 'Vinyl.mdl'), range(64)))
    (path,) = paths
    assert path.read_text() == content
    assert list(path.parent.iterdir()) == [path]
