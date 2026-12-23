"""Keyed collection of Peds, ticked every physics step and posed once per rendered frame."""

from __future__ import annotations

import numpy as np

from isaac_utils.utils.render_only import env_of
from peds.ped import Ped
from peds.write import SkelWriter


class PedRegistry:
    """Advances root motion for every spawned Ped, then hands poses to a writer."""

    def __init__(self, writer: SkelWriter, substeps_per_frame: int) -> None:
        self._writer = writer
        self._peds: dict[str, Ped] = {}
        self._owners: dict[str, int | None] = {}
        self._substeps_per_frame = substeps_per_frame
        self._substep = 0
        self._pending_dt = 0.0
        self._env_stamps: dict[tuple[int | None, str], float] = {}

    def set_substeps_per_frame(self, substeps_per_frame: int) -> None:
        self._substeps_per_frame = substeps_per_frame

    def spawn(self, sim_path: str, ped: Ped, owner: int | None = None) -> None:
        if sim_path in self._peds:
            import carb

            carb.log_warn(f"peds: overwriting existing ped at {sim_path}")
        self._peds[sim_path] = ped
        self._owners[sim_path] = owner

    def get(self, sim_path: str) -> Ped | None:
        return self._peds.get(sim_path)

    def remove(self, sim_path: str) -> None:
        self._owners.pop(sim_path, None)
        if self._peds.pop(sim_path, None) is None:
            import carb

            carb.log_warn(f"peds: remove called for unknown ped {sim_path}")

    def begin_frame(self) -> None:
        """Count the coming physics steps as one rendered frame."""
        self._substep = 0

    def tick(self, sim_time: float, dt: float) -> None:
        """On the last physics step of a rendered frame, write the root and pose of each ped over the time since its last write."""
        self._pending_dt += dt
        self._substep += 1
        if self._substep < self._substeps_per_frame:
            return
        dt, self._pending_dt, self._substep = self._pending_dt, 0.0, 0
        for ped in self._peds.values():
            self._draw(ped, ped.desired_root(dt), sim_time, dt)

    def draw_env(self, now: float, owner: int | None, env: str) -> None:
        """Write the peds of `env` at `now`, and those of the owner's envs whose own packets stay out."""
        self._env_stamps[owner, env] = now
        for sim_path, ped in self._peds.items():
            if self._owners[sim_path] != owner or ped.drawn_at == now:
                continue
            ped_env = env_of(ped.prim_path)
            last = ped.drawn_at if ped.drawn_at is not None else now
            if ped_env != env:
                stamp = self._env_stamps.get((owner, ped_env))
                if now < last or (stamp is not None and abs(now - stamp) <= Ped.MAX_EXTRAPOLATION):
                    continue
            ped.drawn_at = now
            self._draw(ped, ped.root_at(now), now, max(0.0, now - last))

    def _draw(self, ped: Ped, root: tuple[np.ndarray, np.ndarray], sim_time: float, dt: float) -> None:
        pose = ped.provider.evaluate(sim_time, dt)
        if ped.soles is not None:
            ped.ground_z = -ped.soles.height(pose)
        self._writer.set_root(ped, *root)
        self._writer.write(ped, pose)
