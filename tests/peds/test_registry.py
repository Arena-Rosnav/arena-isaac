from __future__ import annotations

import numpy as np
import pytest

from peds.ped import Ped
from peds.providers.base import JointPose
from peds.registry import PedRegistry

_IDENTITY = [0.0, 0.0, 0.0, 1.0]
_STEP = 0.004


class _BlendProvider:
    """Records the dt of every evaluation."""

    def __init__(self) -> None:
        self.dts: list[float] = []

    def evaluate(self, sim_time: float, dt: float) -> JointPose:
        self.dts.append(dt)
        return JointPose(rotations=np.zeros((1, 4)), translations=np.zeros((1, 3)))


class _RecordingWriter:
    def __init__(self) -> None:
        self.roots: list[np.ndarray] = []
        self.poses = 0

    def set_root(self, ped: Ped, position: np.ndarray, orientation: np.ndarray) -> None:
        self.roots.append(np.array(position))

    def write(self, ped: Ped, pose: JointPose) -> None:
        self.poses += 1


def _walking_ped() -> tuple[Ped, _BlendProvider]:
    provider = _BlendProvider()
    ped = Ped(sim_path="p", prim_path="/World/p", provider=provider)
    ped.update_command(orientation=_IDENTITY, position=[0.0, 0.0, 0.0], velocity=[1.0, 0.0], now=0.0)
    return ped, provider


def test_a_frame_of_five_steps_writes_once_with_the_frame_time() -> None:
    writer = _RecordingWriter()
    registry = PedRegistry(writer, substeps_per_frame=5)
    ped, provider = _walking_ped()
    registry.spawn("p", ped)
    registry.begin_frame()
    for step in range(1, 5):
        registry.tick(step * _STEP, _STEP)
    assert writer.poses == 0
    registry.tick(5 * _STEP, _STEP)
    assert writer.poses == 1
    assert provider.dts == [pytest.approx(5 * _STEP)]
    assert writer.roots[-1][0] == pytest.approx(5 * _STEP)


def test_begin_frame_restarts_the_count_and_keeps_the_unwritten_time() -> None:
    writer = _RecordingWriter()
    registry = PedRegistry(writer, substeps_per_frame=5)
    ped, provider = _walking_ped()
    registry.spawn("p", ped)
    for _ in range(3):
        registry.tick(0.0, _STEP)
    registry.begin_frame()
    for _ in range(4):
        registry.tick(0.0, _STEP)
    assert writer.poses == 0
    registry.tick(0.0, _STEP)
    assert writer.poses == 1
    assert provider.dts == [pytest.approx(8 * _STEP)]
    assert writer.roots[-1][0] == pytest.approx(8 * _STEP)


def test_one_step_per_frame_writes_every_step() -> None:
    writer = _RecordingWriter()
    registry = PedRegistry(writer, substeps_per_frame=1)
    ped, provider = _walking_ped()
    registry.spawn("p", ped)
    for _ in range(3):
        registry.tick(0.0, _STEP)
    assert writer.poses == 3
    assert provider.dts == [pytest.approx(_STEP)] * 3


def test_a_packet_draws_only_the_peds_of_its_owner() -> None:
    writer = _RecordingWriter()
    registry = PedRegistry(writer, substeps_per_frame=1)
    ped_a, provider_a = _walking_ped()
    ped_b, provider_b = _walking_ped()
    registry.spawn("a", ped_a, owner=7)
    registry.spawn("b", ped_b, owner=8)
    registry.draw_env(0.0, 7, "env_0")
    assert provider_a.dts == [0.0]
    assert provider_b.dts == []
    registry.draw_env(_STEP, 7, "env_0")
    registry.draw_env(_STEP, 8, "env_0")
    assert provider_a.dts == [0.0, pytest.approx(_STEP)]
    assert provider_b.dts == [0.0]
    registry.remove("a")
    registry.draw_env(2 * _STEP, 7, "env_0")
    assert len(provider_a.dts) == 2


def _drawn_env_peds(*envs: str) -> tuple[PedRegistry, dict[str, Ped]]:
    registry = PedRegistry(_RecordingWriter(), substeps_per_frame=1)
    peds = {}
    for env in envs:
        peds[env] = Ped(sim_path=f"{env}/p", prim_path=f"/World/{env}/p", provider=_BlendProvider())
        registry.spawn(f"{env}/p", peds[env])
        peds[env].update_command(orientation=_IDENTITY, position=[0.0, 0.0, 0.0], velocity=[1.0, 0.0], now=900.0, stamp_sec=10.0)
    return registry, peds


def test_a_drawn_env_reckons_from_its_packet_time_whatever_the_renderer_clock_reads() -> None:
    registry, peds = _drawn_env_peds("env_0")
    registry.draw_env(10.05, None, "env_0")
    assert peds["env_0"].position[0] == pytest.approx(0.05)


def test_a_standing_packet_time_moves_nobody() -> None:
    registry, peds = _drawn_env_peds("env_0")
    for _ in range(5):
        registry.draw_env(10.05, None, "env_0")
    assert peds["env_0"].position[0] == pytest.approx(0.05)
    assert peds["env_0"].provider.dts == [0.0]


def test_a_late_packet_of_one_env_leaves_the_other_in_place() -> None:
    registry, peds = _drawn_env_peds("env_0", "env_1")
    registry.draw_env(10.0, None, "env_0")
    registry.draw_env(10.0, None, "env_1")
    registry.draw_env(10.2, None, "env_0")
    registry.draw_env(10.1, None, "env_1")
    registry.draw_env(10.3, None, "env_0")
    assert peds["env_0"].position[0] == pytest.approx(0.3)
    assert peds["env_1"].position[0] == pytest.approx(0.1)
    assert sum(peds["env_0"].provider.dts) == pytest.approx(0.3)


def test_an_env_without_packets_is_drawn_on_the_time_of_its_runtime() -> None:
    registry, peds = _drawn_env_peds("env_0", "env_1")
    registry.draw_env(10.2, None, "env_0")
    assert peds["env_1"].position[0] == pytest.approx(0.2)
