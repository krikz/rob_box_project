"""Остановка узлов rob_box_sim без трассы: ``shutdown_rclpy`` / ``publish_on_exit`` в ``main`` (тот же разбег, что #6050, #6200).

Замер 18.12.2026 на образе ``rob_box_sim:hil-9931a27-hilstate`` (rmw_zenoh_cpp 0.1.11, роутер в том же контейнере):
``clock_relay`` под SIGINT - 6 остановок из 6 с ``RCLError: failed to shutdown: rcl_shutdown already called`` из
``rclpy.try_shutdown()`` и кодом выхода 1. Контекст уже закрыл обработчик сигнала rclpy.

Узлы под проверкой - все ``main`` пакета с ``rclpy.init``, не перечнем: новый узел сима сам попадёт под проверку.
"""

import ast
from pathlib import Path

import pytest

from rob_box_sim.ros_exit import ALREADY_SHUT_DOWN, CONTEXT_INVALID, publish_on_exit, shutdown_rclpy

PKG = Path(__file__).resolve().parents[3] / "src" / "rob_box_sim" / "rob_box_sim"
#: Узлы на 18.12.2026 - проверка, что поиск их видит (сам перечень под проверкой собирается поиском).
KNOWN = {
    "camera_stream.py", "ceiling_tags_layout.py", "clock_relay.py", "hil.py", "loc_bench.py", "map_recorder.py",
    "nav_bench.py", "turn_calibration.py",
}


def _main(path: Path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    return next((node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "main"), None)


def _is_rclpy_call(call: ast.Call, *names: str) -> bool:
    func = call.func
    return (
        isinstance(func, ast.Attribute) and isinstance(func.value, ast.Name)
        and func.value.id == "rclpy" and func.attr in names
    )


def _starts_rclpy(main) -> bool:
    return any(isinstance(node, ast.Call) and _is_rclpy_call(node, "init") for node in ast.walk(main))


MAINS = tuple(
    path.relative_to(PKG).as_posix()
    for path in sorted(PKG.rglob("*.py"))
    if (main := _main(path)) is not None and _starts_rclpy(main)
)


class _Rclpy:
    def __init__(self, error=None):
        self.error, self.calls = error, 0

    def try_shutdown(self):
        self.calls += 1
        if self.error is not None:
            raise self.error


def test_the_context_closed_by_the_signal_handler_is_a_normal_stop():
    raced = _Rclpy(RuntimeError(f"failed to shutdown: {ALREADY_SHUT_DOWN} on the given context, at ./src/rcl/init.c:241"))
    shutdown_rclpy(raced)
    assert raced.calls == 1


def test_an_open_context_is_closed_and_other_failures_still_fly():
    calm = _Rclpy()
    shutdown_rclpy(calm)
    assert calm.calls == 1
    with pytest.raises(RuntimeError, match="rmw_shutdown failed"):
        shutdown_rclpy(_Rclpy(RuntimeError("failed to shutdown: rmw_shutdown failed")))


def test_last_publish_into_a_closed_context_is_skipped_and_other_failures_fly():
    def closed():
        raise RuntimeError(f"Failed to publish: publisher's {CONTEXT_INVALID}")

    def broken():
        raise RuntimeError("Failed to publish: rmw_publish failed")

    sent = []
    assert publish_on_exit(closed) is False
    assert publish_on_exit(lambda: sent.append("off")) is True
    assert sent == ["off"]
    with pytest.raises(RuntimeError, match="rmw_publish failed"):
        publish_on_exit(broken)


def test_the_search_sees_every_known_node():
    assert KNOWN <= set(MAINS)


@pytest.mark.parametrize("name", MAINS)
def test_main_closes_rclpy_only_through_the_helper(name):
    main = _main(PKG / name)
    calls = [node for node in ast.walk(main) if isinstance(node, ast.Call)]
    direct = [call for call in calls if _is_rclpy_call(call, "shutdown", "try_shutdown")]
    assert direct == [], "прямой rclpy.shutdown / try_shutdown гонку с обработчиком сигнала не закрывает"
    assert any(isinstance(call.func, ast.Name) and call.func.id == "shutdown_rclpy" for call in calls)


def _spins(main) -> bool:
    return any(isinstance(node, ast.Call) and _is_rclpy_call(node, "spin") for node in ast.walk(main))


#: Узлы, что живут в ``rclpy.spin`` до сигнала. Сторож ``hil`` крутит ``spin_once`` сам и прерывание намеренно не
#: ловит: прерванный ``precheck`` обязан выйти не нулём, иначе ``hil_run.sh`` поднимет Gazebo.
SPINNERS = tuple(name for name in MAINS if _spins(_main(PKG / name)))


def test_the_long_lived_hil_nodes_spin():
    assert {"camera_stream.py", "ceiling_tags_layout.py", "clock_relay.py"} <= set(SPINNERS)


@pytest.mark.parametrize("name", SPINNERS)
def test_spinning_nodes_treat_an_external_shutdown_as_a_stop(name):
    """``rclpy.spin`` после закрытия контекста обработчиком сигнала бросает ``ExternalShutdownException``, а не
    ``KeyboardInterrupt``: узел, что ловит только второе, падает с трассой."""
    main = _main(PKG / name)
    caught = {
        ast.unparse(handler.type)
        for node in ast.walk(main) if isinstance(node, ast.Try)
        for handler in node.handlers if handler.type is not None
    }
    assert any("ExternalShutdownException" in names for names in caught), caught
