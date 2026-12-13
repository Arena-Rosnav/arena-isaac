"""Runtime glue between the pedestrian services and the UsdSkel ped registry.

Instantiated once from run_isaacsim after the World exists, whose physics
callback calls tick every step and whose main loop calls begin_frame before
each rendered frame. The four pedestrian services call the module-level
spawn/update/move/delete helpers, which forward to the singleton.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import TYPE_CHECKING

import carb
import numpy as np
import omni.usd
from isaacsim.core.utils.prims import create_prim, delete_prim
from pxr import Gf, Sdf, Usd, UsdSkel, Vt

from arena_assets.rig import Rig, load_rig
from isaac_utils.utils import render_only
from isaac_utils.utils.path import world_path
from isaac_utils.utils.prim import ensure_path
from peds.cache import convert_cached
from peds.convert import parse_actor
from peds.ground import Soles
from peds.ped import Ped
from peds.providers.external import ExternalPoseProvider
from peds.registry import PedRegistry
from peds.write import anim_prim_path, make_writer

if TYPE_CHECKING:
    from isaacsim.core.api import World


class PedRuntime:
    """Owns the registry, the shared writer, and the per-ped wire providers."""

    def __init__(self, world: World, substeps_per_frame: int) -> None:
        self._world = world
        self._writer = make_writer()
        self._registry = PedRegistry(self._writer, substeps_per_frame)
        self._externals: dict[str, ExternalPoseProvider] = {}

    def set_substeps_per_frame(self, substeps_per_frame: int) -> None:
        self._registry.set_substeps_per_frame(substeps_per_frame)

    def begin_frame(self) -> None:
        self._registry.begin_frame()

    def tick(self, dt: float) -> None:
        with Sdf.ChangeBlock():
            self._registry.tick(float(self._world.current_time), float(dt))

    def tick_at(self, sim_time: float, dt: float, owner: int | None = None) -> None:
        self._registry.set_substeps_per_frame(1)
        self._registry.begin_frame()
        with Sdf.ChangeBlock():
            self._registry.tick(sim_time, dt, owner)

    def spawn(self, name: str, position: np.ndarray, orientation: np.ndarray, model_source: str) -> None:
        """Reference the cached actor, author a per-ped SkelAnimation, and register it.

        Raises on any failure so the service maps it to FAILED_CREATE.
        """
        cache_dir = Path(convert_cached(model_source))
        meta = json.loads((cache_dir / "meta.json").read_text())
        joint_order = tuple(str(joint) for joint in meta["joints"])
        neutral_rotations = np.asarray(meta["neutral"]["rotations_xyzw"], dtype=float)
        neutral_translations = np.asarray(meta["neutral"]["translations"], dtype=float)

        rest = meta.get("rest", meta["neutral"])
        rest_rotations = np.asarray(rest["rotations_xyzw"], dtype=float)
        rest_translations = np.asarray(rest["translations"], dtype=float)
        rig = load_rig(cache_dir / "body.rig") if meta["rig"] else None
        if rig is None:
            carb.log_warn(f"peds: {name} has no .rig, the wire does not drive it: run rig_human on its bundle")
            rig = Rig((), np.zeros(0, dtype=np.int32), np.zeros((0, 4)), (), np.zeros(0, dtype=np.int32), np.zeros(0), np.zeros((0, 4)))
        provider = ExternalPoseProvider(
            joint_order,
            neutral_rotations,
            neutral_translations,
            rig,
            rest_rotations=rest_rotations,
            rest_translations=rest_translations,
        )

        prim_path = world_path(name)
        ensure_path(os.path.dirname(prim_path))
        create_prim(prim_path, "Xform", usd_path=str(cache_dir / "character.usda"))
        self._author_animation(prim_path, joint_order, rest_translations)

        ped = Ped(sim_path=name, prim_path=prim_path, provider=provider)
        ground_z = parse_actor(model_source).ground_z
        if ground_z is not None:
            ped.ground_z = ground_z
        if meta["soles"]:
            index = {path: i for i, path in enumerate(joint_order)}
            parents = [index[path.rsplit("/", 1)[0]] if "/" in path else -1 for path in joint_order]
            ped.soles = Soles(parents, [sole["joint"] for sole in meta["soles"]], np.array([sole["point"] for sole in meta["soles"]]))
        ped.teleport(np.asarray(position, dtype=float), np.asarray(orientation, dtype=float))

        self._registry.spawn(name, ped, render_only.OWNER)
        if meta["rig"]:
            self._externals[name] = provider
        self._writer.set_root(ped, ped.position, ped.orientation)

    def update(
        self,
        name: str,
        position: tuple[float, float, float],
        orientation: tuple[float, float, float, float],
        velocity: tuple[float, float],
        animation_state: int,
        body_joints: list[str],
        body_rotations: list[tuple[float, float, float, float]],
        root_offset: tuple[float, float, float],
        driver_names: list[str],
        driver_positions: list[float],
        stamp_sec: float,
    ) -> bool:
        """Dead-reckoned per-tick command plus the wire's body pose and driver angles.

        animation_state is consumed upstream by the source that authors the
        wire pose, it selects nothing here.
        """
        ped = self._registry.get(name)
        if ped is None:
            return False

        ped.update_command(
            np.asarray(position, dtype=float),
            np.asarray(orientation, dtype=float),
            np.asarray(velocity, dtype=float),
            float(self._world.current_time),
            stamp_sec=stamp_sec,
        )
        if body_joints and (external := self._externals.get(name)) is not None:
            external.push(stamp_sec, body_joints, body_rotations, root_offset, driver_names, driver_positions)
        return True

    def move(self, name: str, position: tuple[float, float, float], orientation: tuple[float, float, float, float]) -> bool:
        """Hard teleport: reset gait phase and write the root pose immediately."""
        ped = self._registry.get(name)
        if ped is None:
            return False
        ped.teleport(np.asarray(position, dtype=float), np.asarray(orientation, dtype=float))
        self._writer.set_root(ped, ped.position, ped.orientation)
        return True

    def delete(self, name: str) -> bool:
        ped = self._registry.get(name)
        if ped is None:
            return False
        self._registry.remove(name)
        self._externals.pop(name, None)
        delete_prim(ped.prim_path)
        return True

    def _author_animation(self, prim_path: str, joint_order: tuple[str, ...], rest_translations: np.ndarray) -> None:
        """Author a local SkelAnimation and bind it as the skeleton's animation source."""
        stage = omni.usd.get_context().get_stage()

        anim_path = anim_prim_path(prim_path)
        anim = UsdSkel.Animation.Define(stage, anim_path)
        anim.CreateJointsAttr(Vt.TokenArray(list(joint_order)))

        anim.CreateTranslationsAttr(Vt.Vec3fArray([Gf.Vec3f(float(t[0]), float(t[1]), float(t[2])) for t in rest_translations]))
        anim.CreateRotationsAttr(Vt.QuatfArray([Gf.Quatf(1.0, 0.0, 0.0, 0.0) for _ in joint_order]))
        anim.CreateScalesAttr(Vt.Vec3hArray([Gf.Vec3h(1.0, 1.0, 1.0) for _ in joint_order]))

        skeleton = _find_skeleton(stage, prim_path)
        if skeleton is None:
            raise ValueError(f"peds: no Skeleton found under {prim_path}")
        binding = UsdSkel.BindingAPI.Apply(skeleton.GetPrim())
        binding.CreateAnimationSourceRel().SetTargets([Sdf.Path(anim_path)])


def _find_skeleton(stage: Usd.Stage, root_path: str) -> UsdSkel.Skeleton | None:
    root = stage.GetPrimAtPath(root_path)
    if not root or not root.IsValid():
        return None
    for prim in Usd.PrimRange(root):
        skeleton = UsdSkel.Skeleton(prim)
        if skeleton:
            return skeleton
    return None


_runtime: PedRuntime | None = None


def initialize(world: World, substeps_per_frame: int) -> None:
    global _runtime
    _runtime = PedRuntime(world, substeps_per_frame)


def _get() -> PedRuntime:
    if _runtime is None:
        raise RuntimeError("peds runtime not initialized")
    return _runtime


def set_substeps_per_frame(substeps_per_frame: int) -> None:
    _get().set_substeps_per_frame(substeps_per_frame)


def begin_frame() -> None:
    _get().begin_frame()


def tick(dt: float) -> None:
    _get().tick(dt)


def tick_at(sim_time: float, dt: float, owner: int | None = None) -> None:
    _get().tick_at(sim_time, dt, owner)


def spawn(name: str, position: np.ndarray, orientation: np.ndarray, model_source: str) -> None:
    _get().spawn(name, position, orientation, model_source)


def update(
    name: str,
    position: tuple[float, float, float],
    orientation: tuple[float, float, float, float],
    velocity: tuple[float, float],
    animation_state: int,
    body_joints: list[str],
    body_rotations: list[tuple[float, float, float, float]],
    root_offset: tuple[float, float, float],
    driver_names: list[str],
    driver_positions: list[float],
    stamp_sec: float,
) -> bool:
    return _get().update(name, position, orientation, velocity, animation_state, body_joints, body_rotations, root_offset, driver_names, driver_positions, stamp_sec)


def move(name: str, position: tuple[float, float, float], orientation: tuple[float, float, float, float]) -> bool:
    return _get().move(name, position, orientation)


def delete(name: str) -> bool:
    return _get().delete(name)
