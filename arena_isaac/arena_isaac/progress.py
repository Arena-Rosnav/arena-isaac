"""Tells the clients of a blocked Isaac Sim that it still compiles."""

import os
import threading
from collections.abc import Callable, Iterable, Mapping, Sequence
from pathlib import Path

TOPIC = "/isaac/progress"
PERIOD_S = 5.0
FILLED_BYTES = 100_000_000


def cache_roots(environ: Mapping[str, str]) -> list[Path]:
    """The directories Isaac Sim writes compiled materials, shaders and textures to."""
    home = Path(environ.get("HOME", "/root"))
    roots = [home / ".cache" / "ov", home / ".nv" / "ComputeCache"]
    if app := environ.get("CARB_APP_PATH"):
        roots.append(Path(app) / "cache")
    return roots


def cache_state(roots: Iterable[Path]) -> tuple[int, int]:
    """File count and total size below the roots."""
    count = size = 0
    for root in roots:
        for directory, _, names in os.walk(root):
            for name in names:
                try:
                    size += os.stat(os.path.join(directory, name)).st_size
                except FileNotFoundError:
                    continue
                count += 1
    return count, size


def is_first_start(roots: Iterable[Path]) -> bool:
    """Whether the caches are still smaller than one complete start leaves them."""
    return cache_state(roots)[1] < FILLED_BYTES


def watch(roots: Sequence[Path], report: Callable[[], object], stop: threading.Event, period_s: float = PERIOD_S) -> None:
    """Call report after every period in which the caches changed, until stop is set."""
    seen = cache_state(roots)
    while not stop.wait(period_s):
        now = cache_state(roots)
        if now != seen:
            seen = now
            report()


def start(report: Callable[[], object]) -> Callable[[], None]:
    """Watch the caches from a daemon thread, the returned call ends it."""
    done = threading.Event()
    watcher = threading.Thread(target=watch, args=(cache_roots(os.environ), report, done), name="cache-progress", daemon=True)
    watcher.start()

    def stop() -> None:
        done.set()
        watcher.join(1.0)

    return stop
