"""Штатная остановка узлов voice-assistant (SIGINT от launch) без трейсбека: в ``main`` - ``shutdown_rclpy(rclpy)``.

Журнал робота 16.12.2026 08:45:55Z, 09:56:02Z, 10:00:41Z: при каждой остановке контейнера все девять узлов падали с
``RCLError: failed to shutdown: rcl_shutdown already called`` и «process has died … exit code 1» - контекст уже
закрыл обработчик SIGINT rclpy, а ``finally`` звал ``rclpy.shutdown()`` второй раз. Шум в журнале выглядел как
падение всех узлов разом.

#5988 поставил ``rclpy.try_shutdown()`` - журнал 16.12.2026 18:56:35Z (переключение стенда HIL): те же девять падений,
уже из ``Context.try_shutdown``: на ``ok()`` контекст жив, к ``shutdown()`` его закрыл поток обработчика сигнала
(rmw_zenoh закрывает сессию не мгновенно). Теперь ``rob_box_mcp_tools.ros_exit.shutdown_rclpy`` глотает ровно этот
отказ.

Узлы под проверкой - не перечнем, а все ``main`` пакетов голоса с ``rclpy.init``: ``face_sightings_node`` (17.12) прошёл
мимо перечня и падал той же трассой на каждой остановке voice-assistant (журнал 17.12 20:00Z - 18.12 04:45Z, 26 раз).
"""

import ast
from pathlib import Path
from typing import Optional

import pytest

from rob_box_mcp_tools.ros_exit import ALREADY_SHUT_DOWN, CONTEXT_INVALID, publish_on_exit, shutdown_rclpy

SRC = Path(__file__).resolve().parents[4]
#: Пакеты контейнера voice-assistant: их узлы закрывают rclpy помощником ``rob_box_mcp_tools.ros_exit``.
PACKAGES = ("rob_box_voice", "rob_box_mcp_tools")
#: Узлы на 18.12.2026 - проверка, что поиск их видит (сам перечень под проверкой собирается поиском).
KNOWN = {
    "audio_node.py", "command_node.py", "dialog_node.py", "led_node.py", "sound_node.py", "speaker_id_node.py",
    "stt_node.py", "tts_node.py", "mcp_server.py", "face_sightings_node.py",
}


def _main(path: Path) -> Optional[ast.FunctionDef]:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    return next((node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "main"), None)


def _rclpy_calls(main: ast.FunctionDef) -> list:
    return [
        call.func.attr
        for call in ast.walk(main)
        if isinstance(call, ast.Call)
        and isinstance(call.func, ast.Attribute)
        and isinstance(call.func.value, ast.Name)
        and call.func.value.id == "rclpy"
    ]


def _rclpy_shutdowns(main: ast.FunctionDef) -> list:
    return [name for name in _rclpy_calls(main) if name in ("shutdown", "try_shutdown")]


def _ros_mains() -> list:
    """Модули пакетов, чей ``main`` поднимает rclpy (``rclpy.init``), - пути от ``src``."""
    found = []
    for package in PACKAGES:
        for path in sorted((SRC / package / package).rglob("*.py")):
            main = _main(path)
            if main is not None and "init" in _rclpy_calls(main):
                found.append(path.relative_to(SRC).as_posix())
    return found


MAINS = _ros_mains()


def _helper_calls(main: ast.FunctionDef) -> int:
    return sum(
        1 for call in ast.walk(main)
        if isinstance(call, ast.Call) and isinstance(call.func, ast.Name) and call.func.id == "shutdown_rclpy"
    )


def test_the_search_sees_every_known_node():
    assert KNOWN <= {Path(relative).name for relative in MAINS}


@pytest.mark.parametrize("relative", MAINS)
def test_main_shuts_rclpy_down_through_the_race_proof_helper(relative):
    main = _main(SRC / relative)
    assert _rclpy_shutdowns(main) == [], "прямой rclpy.shutdown / try_shutdown гонку с обработчиком SIGINT не закрывает"
    assert _helper_calls(main) == 1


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


# --- последняя публикация на остановке (audio_node, журнал 16.12.2026 22:27Z, 23:06Z; 17.12 00:16Z) --------------


def _publish(error=None):
    sent = []

    def publish():
        if error is not None:
            raise error
        sent.append("stopped")

    return publish, sent


def test_last_publish_into_a_closed_context_is_a_normal_stop():
    error = RuntimeError(f"Failed to publish: publisher's {CONTEXT_INVALID}, at ./src/rcl/publisher.c:389")
    publish, sent = _publish(error)
    assert publish_on_exit(publish) is False and sent == []


def test_last_publish_into_an_open_context_goes_out_and_other_failures_fly():
    publish, sent = _publish()
    assert publish_on_exit(publish) is True and sent == ["stopped"]
    failing, _ = _publish(RuntimeError("Failed to publish: rmw_publish failed"))
    with pytest.raises(RuntimeError, match="rmw_publish failed"):
        publish_on_exit(failing)


def test_audio_node_publishes_its_stopped_state_through_the_helper():
    """``AudioNode.shutdown`` публиковал ``stopped`` напрямую: при закрытом контексте - трасса и «exit code 1»."""
    tree = ast.parse((SRC / "rob_box_voice/rob_box_voice/audio_node.py").read_text(encoding="utf-8"))
    node_class = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "AudioNode")
    shutdown = next(n for n in node_class.body if isinstance(n, ast.FunctionDef) and n.name == "shutdown")
    calls = [c for c in ast.walk(shutdown) if isinstance(c, ast.Call)]
    helper = [c for c in calls if isinstance(c.func, ast.Name) and c.func.id == "publish_on_exit"]
    assert len(helper) == 1
    direct = [c for c in calls if isinstance(c.func, ast.Attribute) and c.func.attr == "publish_state"]
    inside = set(map(id, ast.walk(helper[0])))
    assert all(id(c) in inside for c in direct), "publish_state - только внутри помощника"
