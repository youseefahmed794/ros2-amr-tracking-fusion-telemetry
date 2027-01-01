"""Offline duration control boundary, without ROS or a simulator."""
import ast
from pathlib import Path

import pytest


def duration_prefix():
    path = Path(__file__).resolve().parents[1] / 'scripts/capture_readiness_gazebo.py'
    tree = ast.parse(path.read_text())
    func = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'capture')
    # Only execute the exact duration validation and conversion before any IO.
    func.body = func.body[:2] + [ast.Return(value=ast.Name(id='window_ns', ctx=ast.Load()))]
    module = ast.fix_missing_locations(ast.Module(body=[func], type_ignores=[]))
    env = {}
    exec(compile(module, str(path), 'exec'), env)
    return env['capture']


def test_original_default_and_long_window():
    prefix = duration_prefix()
    assert prefix(None, None, None) == 10_000_000_000
    assert prefix(None, None, None, 30) == 30_000_000_000


@pytest.mark.parametrize('bad', [0, 9, 11, 29, 31, 30.0, True, '30'])
def test_duration_is_not_arbitrary(bad):
    with pytest.raises(ValueError):
        duration_prefix()(None, None, None, bad)
