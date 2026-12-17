"""Остановка узлов Sound Pi вне голоса без трассы (supervisor, arbiter, telegram): ``shutdown_rclpy`` в ``main``.

Журнал робота на каждой выкатке (16.12.2026 22:18Z, 17.12 00:35:05Z): ``supervisor_node``, ``arbiter_node`` и
``telegram_node`` падали на ``rclpy.shutdown()`` / ``try_shutdown()`` с ``RCLError: failed to shutdown:
rcl_shutdown already called`` - контекст уже закрыл обработчик SIGINT (тот же разбег, что у узлов голоса, #6050).
"""

import ast
from pathlib import Path

import pytest

from rob_box_supervisor.ros_exit import ALREADY_SHUT_DOWN, shutdown_rclpy

SRC = Path(__file__).resolve().parents[3]
MAINS = (
    "rob_box_supervisor/rob_box_supervisor/supervisor_node.py",
    "rob_box_supervisor/rob_box_supervisor/arbiter_node.py",
    "rob_box_telegram/rob_box_telegram/telegram_node.py",
)


class _Rclpy:
    def __init__(self, error=None):
        self.error, self.calls = error, 0

    def try_shutdown(self):
        self.calls += 1
        if self.error is not None:
            raise self.error


def test_the_context_closed_by_the_signal_handler_is_a_normal_stop():
    raced = _Rclpy(RuntimeError(f"failed to shutdown: {ALREADY_SHUT_DOWN} on the given context"))
    shutdown_rclpy(raced)
    assert raced.calls == 1


def test_an_open_context_is_closed_and_other_failures_still_fly():
    calm = _Rclpy()
    shutdown_rclpy(calm)
    assert calm.calls == 1
    with pytest.raises(RuntimeError, match="rmw_shutdown failed"):
        shutdown_rclpy(_Rclpy(RuntimeError("failed to shutdown: rmw_shutdown failed")))


@pytest.mark.parametrize("relative", MAINS)
def test_main_closes_rclpy_only_through_the_helper(relative):
    tree = ast.parse((SRC / relative).read_text(encoding="utf-8"))
    main = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "main")
    calls = [c for c in ast.walk(main) if isinstance(c, ast.Call)]
    direct = [c for c in calls if isinstance(c.func, ast.Attribute) and isinstance(c.func.value, ast.Name)
              and c.func.value.id == "rclpy" and c.func.attr in ("shutdown", "try_shutdown")]
    assert direct == [], "прямой rclpy.shutdown / try_shutdown гонку с обработчиком SIGINT не закрывает"
    assert sum(isinstance(c.func, ast.Name) and c.func.id == "shutdown_rclpy" for c in calls) == 1
