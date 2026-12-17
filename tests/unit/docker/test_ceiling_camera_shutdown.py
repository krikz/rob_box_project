"""Остановка контейнера ceiling-camera без трассы: контекст rclpy закрывает обработчик SIGINT.

Журнал робота 16-17.12.2026 (последний раз 01:13:10Z): ``ceiling_tags_seen.py`` (``rclpy.shutdown()``) и
``ceiling_tag_feed.py`` (``rclpy.try_shutdown()``) падали на остановке с ``RCLError: failed to shutdown: rcl_shutdown
already called`` - тот же разбег, что у узлов голоса (#6050). ROS не нужен.
"""

from __future__ import annotations

import ast
import importlib.util
import sys
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[3] / "docker" / "vision" / "scripts" / "ceiling-camera"
NAMES = ("ceiling_tags_seen", "ceiling_tag_feed")


def _load(name):
    spec = importlib.util.spec_from_file_location(f"_shutdown_{name}", SCRIPTS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses ищут модуль класса в sys.modules
    spec.loader.exec_module(module)
    return module


class _Ros:
    def __init__(self, error=None):
        self.error, self.calls = error, 0

    def try_shutdown(self):
        self.calls += 1
        if self.error is not None:
            raise self.error


@pytest.mark.parametrize("name", NAMES)
def test_context_closed_by_the_signal_handler_is_a_normal_stop(name):
    module = _load(name)
    raced = _Ros(RuntimeError(f"failed to shutdown: {module.ALREADY_SHUT_DOWN} on the given context"))
    module.shutdown_rclpy(raced)
    assert raced.calls == 1


@pytest.mark.parametrize("name", NAMES)
def test_open_context_is_closed_and_other_failures_still_fly(name):
    module = _load(name)
    calm = _Ros()
    module.shutdown_rclpy(calm)
    assert calm.calls == 1
    with pytest.raises(RuntimeError, match="rmw_shutdown failed"):
        module.shutdown_rclpy(_Ros(RuntimeError("failed to shutdown: rmw_shutdown failed")))


@pytest.mark.parametrize("name", NAMES)
def test_main_closes_rclpy_only_through_the_helper(name):
    tree = ast.parse((SCRIPTS / f"{name}.py").read_text(encoding="utf-8"))
    main = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "main")
    calls = [c for c in ast.walk(main) if isinstance(c, ast.Call)]
    direct = [c for c in calls if isinstance(c.func, ast.Attribute) and isinstance(c.func.value, ast.Name)
              and c.func.value.id == "rclpy" and c.func.attr in ("shutdown", "try_shutdown")]
    assert direct == []
    assert sum(isinstance(c.func, ast.Name) and c.func.id == "shutdown_rclpy" for c in calls) == 1
