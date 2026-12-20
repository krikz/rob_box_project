"""Остановка узлов rob_box_perception без трассы: ``shutdown_rclpy`` / ``publish_on_exit`` в ``main`` (тот же разбег, что #6050).

Журнал робота 16-17.12.2026: на каждой выкатке и переключении стенда узлы падали на ``rclpy.shutdown()`` с ``RCLError:
failed to shutdown: rcl_shutdown already called`` - контекст уже закрыл обработчик SIGINT.

Узлы под проверкой - все ``main`` пакета с ``rclpy.init``, не перечнем: ``observe_node`` (#6158),
``vision_hailo_node`` и ``vision_face_node`` перечень пропустил (``if rclpy.ok(): rclpy.shutdown()`` /
``rclpy.try_shutdown()``).

Lyrical (#6302): обработчик сигнала rclpy закрывает контекст, и ``rclpy.spin`` бросает ``ExternalShutdownException``, а
не ``KeyboardInterrupt``. Проба 20.12.2026 в образе ``rob_box_sim:lyr6302-nav2`` (rmw_zenoh_cpp, свой роутер):
``dock_tag_pose_node`` под SIGINT и SIGTERM (``docker stop``) - 4 остановки из 4 с трассой этого исключения и кодом 1.
Узел, что живёт в ``rclpy.spin``, ловит оба.
"""

import ast
from pathlib import Path

import pytest

from rob_box_perception.ros_exit import ALREADY_SHUT_DOWN, CONTEXT_INVALID, publish_on_exit, shutdown_rclpy

PKG = Path(__file__).resolve().parents[1] / "rob_box_perception"
#: Узлы на 18.12.2026 - проверка, что поиск их видит (сам перечень под проверкой собирается поиском).
KNOWN = {
    "battery_state_node.py", "ceiling_relocalization_node.py", "context_aggregator_node.py", "dock_tag_pose_node.py",
    "health_monitor.py", "observe_node.py", "perception_bridge.py", "tag_relocalization_node.py",
    "vision_face_node.py", "vision_hailo_node.py",
}


def _main(path: Path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    return next((node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "main"), None)


def _starts_rclpy(main) -> bool:
    return any(
        isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute) and isinstance(c.func.value, ast.Name)
        and c.func.value.id == "rclpy" and c.func.attr == "init"
        for c in ast.walk(main)
    )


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
    raced = _Rclpy(RuntimeError(f"failed to shutdown: {ALREADY_SHUT_DOWN} on the given context"))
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
    assert publish_on_exit(lambda: sent.append("stop")) is True and sent == ["stop"]
    with pytest.raises(RuntimeError, match="rmw_publish failed"):
        publish_on_exit(broken)


def test_the_search_sees_every_known_node():
    assert KNOWN <= set(MAINS)


@pytest.mark.parametrize("name", MAINS)
def test_main_closes_rclpy_only_through_the_helper(name):
    main = _main(PKG / name)
    calls = [c for c in ast.walk(main) if isinstance(c, ast.Call)]
    direct = [c for c in calls if isinstance(c.func, ast.Attribute) and isinstance(c.func.value, ast.Name)
              and c.func.value.id == "rclpy" and c.func.attr in ("shutdown", "try_shutdown")]
    assert direct == [], "прямой rclpy.shutdown / try_shutdown гонку с обработчиком SIGINT не закрывает"
    assert any(isinstance(c.func, ast.Name) and c.func.id == "shutdown_rclpy" for c in calls)


def _spins(main) -> bool:
    return any(
        isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute) and isinstance(c.func.value, ast.Name)
        and c.func.value.id == "rclpy" and c.func.attr == "spin"
        for c in ast.walk(main)
    )


#: Узлы, что живут в ``rclpy.spin`` до сигнала.
SPINNERS = tuple(name for name in MAINS if _spins(_main(PKG / name)))


def test_the_long_lived_nodes_spin():
    assert {"dock_tag_pose_node.py", "vision_face_node.py", "vision_hailo_node.py"} <= set(SPINNERS)


@pytest.mark.parametrize("name", SPINNERS)
def test_spinning_nodes_treat_an_external_shutdown_as_a_stop(name):
    """``rclpy.spin`` после закрытия контекста обработчиком сигнала бросает ``ExternalShutdownException``, а не
    ``KeyboardInterrupt``: узел, что ловит только второе, падает с трассой и кодом 1."""
    main = _main(PKG / name)
    caught = {
        ast.unparse(handler.type)
        for node in ast.walk(main) if isinstance(node, ast.Try)
        for handler in node.handlers if handler.type is not None
    }
    assert any("ExternalShutdownException" in names for names in caught), caught


@pytest.mark.parametrize(
    ("name", "node_class"),
    [("vision_hailo_node.py", "VisionHailoNode"), ("vision_face_node.py", "VisionFaceNode")],
)
def test_vision_nodes_wait_for_the_first_frame_inside_the_stop_guard(name, node_class):
    """Конструктор узла зрения ждёт первый кадр (``first_frame_timeout_sec``, до 120 с, #4532): сигнал в это время -
    ``ExternalShutdownException`` из ``spin_once``. Узел создаётся внутри ``try``, что его ловит, - иначе трасса."""
    main = _main(PKG / name)
    guarded = [
        node for node in ast.walk(main) if isinstance(node, ast.Try)
        and any(h.type is not None and "ExternalShutdownException" in ast.unparse(h.type) for h in node.handlers)
    ]
    built_inside = {
        c.func.id
        for guard in guarded for statement in guard.body for c in ast.walk(statement)
        if isinstance(c, ast.Call) and isinstance(c.func, ast.Name)
    }
    assert node_class in built_inside
