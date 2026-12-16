"""Spawned robots held at their spawn pose on every physics step until their first teleport."""

from __future__ import annotations

import attrs
import carb
import numpy as np
from isaacsim.core.experimental.prims import Articulation


@attrs.define
class _Hold:
    positions: np.ndarray
    orientations: np.ndarray
    view: Articulation | None = None
    warned: bool = False


_holds: dict[str, _Hold] = {}


def attach(articulation_path: str, positions: np.ndarray, orientations: np.ndarray) -> None:
    """Hold the articulation's root at this world pose, wxyz orientation."""
    _holds[articulation_path] = _Hold(positions, orientations)


def release(articulation_path: str) -> None:
    """Stop holding the articulation, a no-op when it is not held."""
    _holds.pop(articulation_path, None)


def tick() -> None:
    """Put every held root back at its pose without velocity."""
    for path, hold in _holds.items():
        try:
            view = Articulation(path) if hold.view is None else hold.view
            view.set_world_poses(hold.positions, hold.orientations)
            view.set_velocities(np.zeros((1, 3)), np.zeros((1, 3)))
            hold.view = view
        except Exception as error:
            hold.view = None
            if not hold.warned:
                hold.warned = True
                carb.log_warn(f"arena: hold of {path} at its spawn pose failed: {error}")


__all__ = ['attach', 'release', 'tick']
