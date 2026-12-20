from __future__ import annotations

import ast
import math
import types
from pathlib import Path

import pytest

_TRANSFORM = Path(__file__).resolve().parents[1] / "arena_isaac" / "isaac_utils" / "graphs" / "transform.py"


@pytest.fixture
def step():
    """Run the script node on a planar pose, returning its linear and angular output."""
    script = next(ast.literal_eval(node.value) for node in ast.parse(_TRANSFORM.read_text()).body if isinstance(node, ast.Assign) and node.targets[0].id == "_BASE_TWIST_SCRIPT")
    namespace: dict = {}
    exec(script, namespace)
    db = types.SimpleNamespace(outputs=types.SimpleNamespace(), per_instance_state=types.SimpleNamespace())
    namespace["setup"](db)

    def run(time: float, x: float, y: float, yaw: float) -> tuple[list[float], list[float]]:
        db.inputs = types.SimpleNamespace(time=time, translation=(x, y, 0.0), quaternion=(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))
        namespace["compute"](db)
        return db.outputs.linear, db.outputs.angular

    return run


def test_a_base_driving_along_its_heading_reads_forward_speed(step) -> None:
    step(0.0, 0.0, 0.0, math.pi / 2)
    linear, angular = step(0.02, 0.0, 0.02, math.pi / 2)
    assert linear == pytest.approx([1.0, 0.0, 0.0], abs=1e-9)
    assert angular == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)


def test_a_turn_across_the_half_turn_seam_reads_its_yaw_rate(step) -> None:
    step(0.0, 0.0, 0.0, math.pi - 0.01)
    assert step(0.02, 0.0, 0.0, -math.pi + 0.01)[1] == pytest.approx([0.0, 0.0, 1.0])


@pytest.mark.parametrize("pose", [(5.0, 5.0, 0.0), (0.0, 0.0, 2.0)])
def test_a_teleport_reads_zero(step, pose: tuple[float, float, float]) -> None:
    step(0.0, 0.0, 0.0, 0.0)
    assert step(0.02, *pose) == ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])


def test_a_repeated_time_keeps_the_last_reading(step) -> None:
    step(0.0, 0.0, 0.0, 0.0)
    moving = step(0.02, 0.02, 0.0, 0.0)
    assert step(0.02, 0.02, 0.0, 0.0) == moving
