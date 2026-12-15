"""Экран «ГОЛОВА»: разбор /dialog/mind и рассылка событий клиентам мостика (issue #5895)."""

from __future__ import annotations

import json
from types import SimpleNamespace

from rob_box_quest.core import mind_feed as mf


def _msg(**fields) -> SimpleNamespace:
    payload = {"v": 1, "t": 1797353562.5, "agent": "personality", "turn": "1fe9e2130048", "kind": "user"}
    payload.update(fields)
    return SimpleNamespace(data=json.dumps(payload, ensure_ascii=False))


def _parse(**fields):
    return mf.parse_mind(_msg(**fields).data)


def test_user_event_keeps_text_and_source() -> None:
    event, note = _parse(text="  выведи   задержки ллм ", data={"source": "voice"})
    assert note is None
    assert event == {
        "agent": "personality",
        "turn": "1fe9e2130048",
        "kind": "user",
        "text": "выведи задержки ллм",
        "t": 1797353562.5,
        "data": {"source": "voice"},
    }


def test_text_only_for_spoken_kinds() -> None:
    for kind in ("command", "action", "turn"):
        event, _ = _parse(kind=kind, text="navigate_to(кухня) key=sk-123")
        assert event["text"] == "", kind
    for kind in ("heard", "user", "speech"):
        event, _ = _parse(kind=kind, text="привет")
        assert event["text"] == "привет", kind


def test_long_text_is_cut_with_ellipsis() -> None:
    event, _ = _parse(kind="speech", text="а" * 1000)
    assert len(event["text"]) == mf.MAX_TEXT
    assert event["text"].endswith("…")


def test_action_passes_tool_name_and_codes_only() -> None:
    event, note = _parse(
        kind="action",
        data={
            "tool": "navigate_to_waypoint",
            "status": "error",
            "reason": "Traceback: key=sk-123 failed",
            "cls": "action.nav",
            "args": {"name": "кухня"},
        },
    )
    assert event["data"] == {"tool": "navigate_to_waypoint", "status": "error", "cls": "action.nav"}
    assert "отброшено" in note


def test_command_tools_are_names_without_params() -> None:
    event, note = _parse(
        kind="command",
        data={"valid": True, "provider": "DeepSeek/v4", "tools": ["navigate_to", "say(привет)", 5, "x" * 60]},
    )
    assert note is None
    assert event["data"] == {"valid": True, "provider": "DeepSeek/v4", "tools": ["navigate_to"]}


def test_turn_summary_numbers() -> None:
    event, note = _parse(
        kind="turn",
        data={"latency_ms": 1834.26, "llm_calls": 2, "tokens": 640, "stage": "done", "status": "ok", "source": "voice"},
    )
    assert note is None
    assert event["data"] == {
        "latency_ms": 1834.3,
        "llm_calls": 2,
        "tokens": 640,
        "stage": "done",
        "status": "ok",
        "source": "voice",
    }
    bad, note = _parse(kind="turn", data={"latency_ms": float("nan"), "llm_calls": True, "tokens": -5})
    assert bad["data"] == {}
    assert note is not None


def test_heard_without_turn() -> None:
    event, note = _parse(kind="heard", turn="", text="какая погода", data={"reason": "no_wake"})
    assert note is None
    assert event["turn"] == ""
    assert event["data"] == {"reason": "no_wake"}


def test_rejected_messages_have_a_note() -> None:
    assert mf.parse_mind("не json") == (None, "не JSON")
    assert mf.parse_mind("[1, 2]") == (None, "не объект JSON")
    assert mf.parse_mind(None) == (None, "не JSON")
    for fields in (
        {"v": 2},
        {"kind": "chain"},
        {"kind": ["user"]},
        {"agent": "личность"},
        {"agent": None},
        {"turn": "ход 1"},
        {"t": "вчера"},
        {"t": True},
    ):
        event, note = _parse(**fields)
        assert event is None, fields
        assert note, fields


class _Relay:
    def __init__(self) -> None:
        self.sent: list[dict] = []
        self.warnings: list[str] = []
        self.sessions: list[str] = []
        self.clock = 1000.0
        self.relay = mf.MindRelay(self.sent.append, lambda: self.sessions, self.warnings.append, now=lambda: self.clock)


def test_relay_numbers_events_and_sends_to_clients() -> None:
    box = _Relay()
    box.relay.on_message(_msg(text="привет"))
    box.relay.on_message(_msg(kind="speech", text="здравствуй"))
    assert [event["seq"] for event in box.sent] == [1, 2]
    assert box.sent[0]["type"] == "mind_event"
    assert box.sent[0]["ts_ms"] == 1_000_000
    assert box.sent[1]["kind"] == "speech"
    assert box.warnings == []


def test_relay_skips_bad_messages_with_one_warning() -> None:
    box = _Relay()
    for _ in range(3):
        box.relay.on_message(SimpleNamespace(data="мусор"))
    assert box.sent == []
    assert len(box.warnings) == 1
    assert "#5895" in box.warnings[0]


def test_new_session_gets_snapshot_of_last_events() -> None:
    box = _Relay()
    box.relay.on_timer()
    assert box.sent == []  # событий не было — снимка нет
    for index in range(mf.KEEP_EVENTS + 5):
        box.clock += 1.0
        box.relay.on_message(_msg(text=f"фраза {index}"))
    box.sent.clear()
    box.sessions = ["a"]
    box.relay.on_timer()
    assert len(box.sent) == 1
    snapshot = box.sent[0]
    assert snapshot["type"] == "mind_snapshot"
    assert snapshot["seq"] == mf.KEEP_EVENTS + 5
    assert len(snapshot["events"]) == mf.KEEP_EVENTS
    assert snapshot["events"][-1]["text"] == f"фраза {mf.KEEP_EVENTS + 4}"
    box.relay.on_timer()
    assert len(box.sent) == 1  # тот же сеанс — снимок не повторяется
    box.sessions = ["a", "b"]
    box.relay.on_timer()
    assert len(box.sent) == 2
    box.sessions = ["b"]
    box.relay.on_timer()
    assert len(box.sent) == 2  # ушёл сеанс — слать нечего


def test_flood_is_capped_per_second() -> None:
    box = _Relay()
    for _ in range(mf.MAX_EVENTS_PER_S + 10):
        box.relay.on_message(_msg(text="а"))
    assert len(box.sent) == mf.MAX_EVENTS_PER_S
    assert any("в секунду" in warning for warning in box.warnings)
    box.clock += 1.0
    box.relay.on_message(_msg(text="б"))
    assert box.sent[-1]["text"] == "б"


def test_broadcast_failure_and_missing_sessions_do_not_raise() -> None:
    warnings: list[str] = []

    def broken_broadcast(_event: dict) -> None:
        raise RuntimeError("ws closed")

    def no_server() -> list:
        raise AttributeError("ws_server")

    relay = mf.MindRelay(broken_broadcast, no_server, warnings.append, now=lambda: 5.0)
    relay.on_message(_msg(text="привет"))
    relay.on_timer()
    assert relay.seq == 1
    assert any("не разослан" in warning for warning in warnings)
    assert any("нет списка сеансов" in warning for warning in warnings)
