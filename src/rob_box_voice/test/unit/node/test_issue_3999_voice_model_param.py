"""Issue #3999 — узел включает модель голоса из параметра ``voice_model_profile`` и говорит, какая работает.

Главное здесь — отказ. Веса кладёт Ресурсный пак, их может не оказаться на диске; узнавание при этом не выключается, а
остаётся на resemblyzer. Молча так нельзя: векторы у моделей разные, и человек, который представился новой, прежней
незнаком. Поэтому отказ — ошибка в журнале, а имя работающей модели стоит в строке «SpeakerDatabase opened», по
которой её сверяет приёмка (``docker/sound/scripts/trial_checks.sh``).

Узел настоящий, поверх общего ``FakeNode``; база, метрики и прогрев подменены (как в тесте #2885).
"""

from __future__ import annotations

import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

_audio_common = types.ModuleType("audio_common_msgs")
_audio_common_msg = types.ModuleType("audio_common_msgs.msg")
_audio_common_msg.AudioData = MagicMock
sys.modules.setdefault("audio_common_msgs", _audio_common)
sys.modules.setdefault("audio_common_msgs.msg", _audio_common_msg)

for _hw in ("pyaudio", "usb", "usb.core", "usb.util", "sounddevice"):
    sys.modules.setdefault(_hw, MagicMock())

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from rob_box_voice import speaker_id_node as sid_node  # noqa: E402
from rob_box_voice.core import voice_model  # noqa: E402


@pytest.fixture()
def start_node(monkeypatch):
    """``start_node(profile)`` → ``(узел, строки info, строки error)``; какая модель была включена при открытии базы."""
    nodes = []
    logger = MagicMock()

    class _Db:
        def __init__(self, db_path: str) -> None:
            self.model_when_opened = voice_model.active().name

        def close(self) -> None:
            pass

    monkeypatch.setattr(sid_node, "SpeakerDatabase", _Db)
    monkeypatch.setattr(sid_node, "start_metrics_server", lambda port: False)
    monkeypatch.setattr(sid_node.SpeakerIdNode, "_warmup", lambda self: None)
    monkeypatch.setattr(sid_node.voice_epithet, "install", lambda node, submit: None)  # при старте читают базу в пуле
    monkeypatch.setattr(sid_node.SpeakerIdNode, "get_logger", lambda self: logger)
    declare = sid_node.SpeakerIdNode.declare_parameter

    def _start(profile: str):
        def _declare(self, name, default=None, *args, **kwargs):
            return declare(self, name, profile if name == "voice_model_profile" else default, *args, **kwargs)

        monkeypatch.setattr(sid_node.SpeakerIdNode, "declare_parameter", _declare)
        node = sid_node.SpeakerIdNode()
        nodes.append(node)
        node._executor.submit(int).result(timeout=10)  # задачи старта закончились: их ошибки уже в журнале
        info = [call.args[0] for call in logger.info.call_args_list]
        return node, info, [call.args[0] for call in logger.error.call_args_list]

    yield _start
    for node in nodes:
        node._executor.shutdown(wait=True)
    voice_model.activate("")


def _opened(info: list) -> str:
    (line,) = [line for line in info if "SpeakerDatabase opened" in line]
    return line


def test_without_a_profile_the_voice_model_is_resemblyzer(start_node):
    _, info, errors = start_node("")

    assert "voice_model=resemblyzer " in _opened(info)
    assert errors == []


def test_profile_is_active_before_the_database_opens(start_node, monkeypatch):
    model = types.SimpleNamespace(name="campplus-test")
    monkeypatch.setattr(voice_model, "load_profile", lambda path: path)
    monkeypatch.setattr(voice_model, "_open_model", lambda profile: model)

    node, info, errors = start_node("/config/voice_assistant/profile.json")

    assert "voice_model=campplus-test " in _opened(info)
    assert node._db.model_when_opened == "campplus-test"
    assert errors == []


def test_refused_model_is_an_error_in_the_log_and_the_node_lives(start_node, tmp_path):
    node, info, errors = start_node(str(tmp_path / "нет.json"))

    assert "voice_model=resemblyzer " in _opened(info)
    (error,) = errors
    assert "#3999" in error and "resemblyzer" in error and "нет.json" in error
    assert "/audio/speech_audio" in [topic for topic, _ in node._subscribers]
