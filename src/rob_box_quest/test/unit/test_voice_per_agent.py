"""Голос ТАРС и голос личности раздельно (issue #5827, ядро 0.7.84): консоль — агент в ``set_voice`` и голос ТАРС в
``voice_list``.

Слово владельца 15.12.2026 22:51Z: «я хочу сам менять голос тарсу и личности». Робот кладёт голос ТАРС в
``/voice/tts/provider_state`` (ключ ``operator_voice``); шлем выбирает агента в меню «ГОЛОС» и шлёт ``set_voice`` с
``agent``; консоль передаёт его в ``/avatar/set_voice`` и возвращает эхом в ``voice_set_ack``/``voice_set_nack``.
"""

from __future__ import annotations

import asyncio

from rob_box_quest.server import ws_server
from rob_box_quest.streams.voice_picker import (
    VOICE_AGENTS,
    VoicesVerdict,
    operator_voice_kept,
    operator_voice_of,
    robot_voice_of,
    set_voice_request,
    voice_agent,
    voices_snapshot,
)


def test_operator_voice_of_tells_old_robot_from_inherited_voice() -> None:
    assert operator_voice_of({"provider": "yandex", "voice": "alena"}) is None
    assert operator_voice_of({"provider": "yandex", "voice": "alena", "operator_voice": None}) == ""
    assert operator_voice_of({"operator_voice": ""}) == ""
    assert operator_voice_of({"operator_voice": "filipp"}) == "filipp"
    assert operator_voice_of({"operator_voice": 7}) == ""


def test_robot_voice_is_the_owner_choice_not_the_last_reply_voice() -> None:
    """После реплики ТАРС своим голосом ``voice`` — голос ТАРС; голос личности — ``robot_voice`` (#5819, 16.12)."""
    state = {
        "voice": "Russian_ReliableMan",
        "robot_voice": "English_Jovialman",
        "operator_voice": "Russian_ReliableMan",
    }
    assert robot_voice_of(state) == "English_Jovialman"
    assert robot_voice_of({"voice": "alena", "default_voice": "anton"}) == "alena"
    assert robot_voice_of({"robot_voice": "", "voice": "", "default_voice": "anton"}) == "anton"
    assert robot_voice_of({}) is None


def test_latched_voices_keep_operator_voice_known_after_console_restart() -> None:
    """Защёлкнутая ``/voice/tts/voices`` с ключом — голос ТАРС по ней; без ключа — прежнее знание не стирается."""
    assert operator_voice_kept({"operator_voice": "filipp"}, None) == "filipp"
    assert operator_voice_kept({"operator_voice": None}, "filipp") == ""
    assert operator_voice_kept({"voices": []}, "filipp") == "filipp"
    assert operator_voice_kept({"voices": []}, None) is None


def test_voice_agent_accepts_only_known_agents() -> None:
    assert VOICE_AGENTS == ("personality", "operator")
    assert voice_agent({"voice_id": "alena"}) == (None, None)
    assert voice_agent({"agent": "operator"}) == ("operator", None)
    assert voice_agent({"agent": "personality"}) == ("personality", None)
    agent, error = voice_agent({"agent": "robot"})
    assert agent is None
    assert "personality|operator" in error


def test_set_voice_request_carries_agent_only_when_given() -> None:
    assert set_voice_request("alena", None, "yandex", 5) == {
        "voice_id": "alena",
        "preset": None,
        "provider": "yandex",
        "ts_ms": 5,
    }
    assert set_voice_request("filipp", None, "yandex", 5, "operator")["agent"] == "operator"


def test_voices_snapshot_has_operator_voice_only_for_robot_that_tells_it() -> None:
    usable = VoicesVerdict(True, None, 1.0)
    assert "operator_voice" not in voices_snapshot([{"voice_id": "alena"}], usable, "yandex", "alena")
    snapshot = voices_snapshot([{"voice_id": "alena"}], usable, "yandex", "alena", "")
    assert snapshot["operator_voice"] == ""


class _Bridge:
    def __init__(self) -> None:
        self.calls: list[tuple] = []

    def set_voice(self, voice_id, preset, *rest):
        self.calls.append((voice_id, preset, *rest))
        if voice_id == "bogus":
            return False, None, "voice_unavailable", ["alena"]
        return True, voice_id, None, None

    def list_voices_snapshot(self):
        return {"voices": [], "active_provider": "yandex", "active_voice": "alena", "operator_voice": ""}


class _Server:
    def __init__(self) -> None:
        self.bridge = _Bridge()
        self.sent: list[dict] = []
        self.errors: list[str] = []

    def _voice_rate_limit_check(self, _ws, _name, _interval):
        return True

    async def _send(self, _ws, _frame_type, _stream_id, event):
        self.sent.append(event)

    async def _send_error(self, _ws, _stream_id, _code, message):
        self.errors.append(message)


def _run(coroutine) -> None:
    asyncio.run(coroutine)


def test_set_voice_command_passes_agent_and_echoes_it() -> None:
    server = _Server()
    _run(ws_server._json_cmd_set_voice_provider(server, None, {"voice_id": "filipp", "agent": "operator"}))
    assert server.bridge.calls[-1] == ("filipp", None, "operator")
    assert server.sent[-1]["type"] == "voice_set_ack"
    assert server.sent[-1]["agent"] == "operator"
    _run(ws_server._json_cmd_set_voice_provider(server, None, {"voice_id": "bogus", "agent": "operator"}))
    assert server.sent[-1]["type"] == "voice_set_nack"
    assert server.sent[-1]["agent"] == "operator"
    # Без агента — прежний вызов моста и ответ без поля agent.
    _run(ws_server._json_cmd_set_voice_provider(server, None, {"voice_id": "alena"}))
    assert server.bridge.calls[-1] == ("alena", None)
    assert "agent" not in server.sent[-1]


def test_set_voice_command_rejects_unknown_agent() -> None:
    server = _Server()
    _run(ws_server._json_cmd_set_voice_provider(server, None, {"voice_id": "alena", "agent": "robot"}))
    assert server.bridge.calls == []
    assert server.sent == []
    assert "personality|operator" in server.errors[-1]


def test_voice_list_carries_operator_voice() -> None:
    server = _Server()
    _run(ws_server._json_cmd_list_voices(server, None, None, {}))
    assert server.sent[-1]["type"] == "voice_list"
    assert server.sent[-1]["operator_voice"] == ""
