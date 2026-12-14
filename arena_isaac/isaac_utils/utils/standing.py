"""Joint positions a teleport restores, for robots whose ros2_control joints declare an initial_value."""

from __future__ import annotations

import threading
from collections.abc import Mapping

_poses: dict[str, dict[str, float]] = {}
_lock = threading.Lock()


def _key(articulation_path: str) -> str:
    return articulation_path.rstrip('/') or '/'


def register(articulation_path: str, positions: Mapping[str, float]) -> None:
    """Remember the joint positions in radians that every teleport of this articulation restores."""
    with _lock:
        _poses[_key(articulation_path)] = dict(positions)


def unregister(articulation_path: str) -> None:
    """Forget the standing pose of this articulation."""
    with _lock:
        _poses.pop(_key(articulation_path), None)


def pose(articulation_path: str) -> dict[str, float] | None:
    """Joint positions a teleport of this articulation restores, None for a robot without initial positions."""
    with _lock:
        positions = _poses.get(_key(articulation_path))
        return None if positions is None else dict(positions)


__all__ = ['pose', 'register', 'unregister']
