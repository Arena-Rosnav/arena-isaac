import importlib.util
import pathlib

import pytest

pytest.importorskip('launch.actions')

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.utilities import perform_substitutions


def _run_isaacsim_args(**arguments: str) -> list[str]:
    path = pathlib.Path(__file__).parents[1] / 'arena_isaac' / 'launch' / 'run_isaacsim.launch.py'
    spec = importlib.util.spec_from_file_location('run_isaacsim_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    entities = module.generate_launch_description().entities
    for declaration in (entity for entity in entities if isinstance(entity, DeclareLaunchArgument)):
        declaration.visit(context)
    process = next(entity for entity in entities if isinstance(entity, ExecuteProcess))
    return [perform_substitutions(context, part) for part in process.cmd[2:]]


def test_render_domains_reach_run_isaacsim():
    assert 'render_domains:=7,8,9' in _run_isaacsim_args(render_only='true', render_domains='7,8,9')


def test_no_render_domains_serve_the_own_domain():
    assert [arg for arg in _run_isaacsim_args() if arg.startswith('render_domains:=')] == ['render_domains:=']
