"""Isaac's deprecated physics sensor plugin crashes on a robot deleted during play, so arena_isaac never loads it."""

import re
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1] / "arena_isaac"
DEPRECATED = re.compile(r"""(from|import)\s+isaacsim\.sensors\.physics\b(?!\.nodes)|["']isaacsim\.sensors\.physics["']""")


def test_deprecated_physics_sensors_extension_is_never_imported_or_enabled() -> None:
    sources = sorted(PACKAGE.rglob("*.py"))
    assert PACKAGE / "arena_isaac" / "run_isaacsim.py" in sources
    hits = [f"{path.relative_to(PACKAGE)}:{number}" for path in sources for number, line in enumerate(path.read_text().splitlines(), 1) if DEPRECATED.search(line) and "_NODE_EXTENSIONS" not in line]
    assert hits == []
