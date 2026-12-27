"""Files generated for Isaac, one per content."""

import hashlib
import tempfile
from pathlib import Path


def store(content: str, name: str) -> Path:
    """The file holding `content`, named after `name` and the content, written on the first call."""
    directory = Path(tempfile.gettempdir()) / 'isaac_generated'
    stem, suffix = Path(name).stem, Path(name).suffix
    target = directory / f'{stem}_{hashlib.sha256(content.encode()).hexdigest()[:16]}{suffix}'
    if not target.is_file():
        directory.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(delete=False, dir=directory, prefix='.', suffix='.part', mode='w') as part:
            part.write(content)
        Path(part.name).replace(target)
    return target
