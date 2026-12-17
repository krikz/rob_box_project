"""face_node: остановка контейнера led-matrix без трассы (тот же разбег с обработчиком SIGINT, что у голоса, #6050).

Журнал робота на каждой выкатке (16.12.2026 22:18Z, 17.12 00:34:49Z): ``face_node.py`` падал на ``rclpy.shutdown()`` в
``main`` с ``RCLError: failed to shutdown: rcl_shutdown already called`` и «process has died … exit code 1»:
``if rclpy.ok()`` гонку не закрывает - контекст закрыл поток обработчика сигнала между проверкой и вызовом.
"""

from __future__ import annotations

import ast
from pathlib import Path

import pytest

from rob_box_animations import face_node

FACE_NODE = Path(face_node.__file__)


class _Ros:
    def __init__(self, error=None):
        self.error, self.calls = error, 0

    def try_shutdown(self):
        self.calls += 1
        if self.error is not None:
            raise self.error


def test_context_closed_by_the_signal_handler_is_a_normal_stop():
    raced = _Ros(RuntimeError(f"failed to shutdown: {face_node.ALREADY_SHUT_DOWN} on the given context"))
    face_node.shutdown_rclpy(raced)
    assert raced.calls == 1


def test_open_context_is_closed_and_other_failures_still_fly():
    calm = _Ros()
    face_node.shutdown_rclpy(calm)
    assert calm.calls == 1
    with pytest.raises(RuntimeError, match="rmw_shutdown failed"):
        face_node.shutdown_rclpy(_Ros(RuntimeError("failed to shutdown: rmw_shutdown failed")))


def test_main_shuts_rclpy_down_only_through_the_helper():
    tree = ast.parse(FACE_NODE.read_text(encoding="utf-8"))
    main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "main")
    calls = [c for c in ast.walk(main) if isinstance(c, ast.Call)]
    direct = [c for c in calls if isinstance(c.func, ast.Attribute) and isinstance(c.func.value, ast.Name)
              and c.func.value.id == "rclpy" and c.func.attr in ("shutdown", "try_shutdown", "ok")]
    assert direct == [], "rclpy.ok() + rclpy.shutdown() гонку с обработчиком SIGINT не закрывают"
    assert sum(isinstance(c.func, ast.Name) and c.func.id == "shutdown_rclpy" for c in calls) == 1
