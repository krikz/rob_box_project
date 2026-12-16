"""Штатная остановка узлов voice-assistant (SIGINT от launch) без трейсбека: в ``main`` - ``rclpy.try_shutdown()``.

Журнал робота 16.12.2026 08:45:55Z, 09:56:02Z, 10:00:41Z: при каждой остановке контейнера все девять узлов падали с
``RCLError: failed to shutdown: rcl_shutdown already called`` и «process has died … exit code 1» - контекст уже
закрыл обработчик SIGINT rclpy, а ``finally`` звал ``rclpy.shutdown()`` второй раз. Шум в журнале выглядел как
падение всех узлов разом.
"""

import ast
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[4]
MAINS = [f"rob_box_voice/rob_box_voice/{name}.py" for name in (
    "audio_node", "command_node", "dialog_node", "led_node", "sound_node", "speaker_id_node", "stt_node", "tts_node",
)] + ["rob_box_mcp_tools/rob_box_mcp_tools/mcp_server.py"]


def _rclpy_shutdowns(path: Path) -> list:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    main = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "main")
    return [
        call.func.attr
        for call in ast.walk(main)
        if isinstance(call, ast.Call)
        and isinstance(call.func, ast.Attribute)
        and isinstance(call.func.value, ast.Name)
        and call.func.value.id == "rclpy"
        and call.func.attr in ("shutdown", "try_shutdown")
    ]


@pytest.mark.parametrize("relative", MAINS)
def test_main_shuts_rclpy_down_only_if_the_signal_has_not(relative):
    assert _rclpy_shutdowns(SRC / relative) == ["try_shutdown"]
