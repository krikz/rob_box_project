"""Тесты core.tars_console (issue #3253, Ш4): фразы оператора и события хода."""

from __future__ import annotations

import array
import json

from rob_box_quest.core import tars_console as tc


def test_operator_event_from_stt_payload() -> None:
    ev = tc.operator_event({"text": "  включи музыку ", "client_id": "q1", "ts_ms": 1234})
    assert ev is not None
    assert ev["type"] == "tars_console" and ev["kind"] == "operator"
    assert ev["text"] == "включи музыку"
    assert ev["request_id"] == "q1:1234"
    assert ev["ts_ms"] == 1234
    json.dumps(ev)


def test_operator_event_empty_or_bad_payload() -> None:
    assert tc.operator_event({"text": "   "}) is None
    assert tc.operator_event({}) is None
    assert tc.operator_event("text") is None
    assert tc.operator_event(None) is None


def test_operator_events_list_form() -> None:
    assert tc.operator_events({"text": "стоп"})[0]["text"] == "стоп"
    assert tc.operator_events({"text": ""}) == []
    assert tc.operator_events(None) == []


def test_operator_text_is_capped() -> None:
    ev = tc.operator_event({"text": "а" * 5000})
    assert ev is not None and len(ev["text"]) == tc.MAX_OPERATOR_TEXT


def test_turn_events_only_tool_names_no_params() -> None:
    payload = {
        "request_id": "r1",
        "ok": True,
        "summary": "готово",
        "tool_calls": [
            {"name": "play_music", "args": {"signature": "SECRET"}},
            {"name": "set_volume", "arguments": "token=abc"},
        ],
    }
    evs = tc.turn_events(payload)
    assert [e["text"] for e in evs] == ["tool: play_music", "tool: set_volume", "готово"]
    assert [e["kind"] for e in evs] == ["event", "event", "reply"]
    assert all(e["request_id"] == "r1" for e in evs)
    blob = json.dumps(evs)
    assert "SECRET" not in blob and "token" not in blob


def test_turn_events_failure_has_no_error_text() -> None:
    evs = tc.turn_events({"request_id": "r2", "ok": False, "error": "key=sk-123", "tool_calls": []})
    assert [e["text"] for e in evs] == ["ошибка хода"]
    assert "sk-123" not in json.dumps(evs)


def test_failed_turn_reports_a_sent_task_without_leaking_arguments_or_error() -> None:
    call = {"name": "personality_task", "status": "done", "task": "PRIVATE", "summary": "PRIVATE"}
    result = {"request_id": "r4", "ok": False, "summary": "SECRET", "tool_calls": [call]}
    events = tc.turn_events(result)
    assert events[-1]["text"] == "Ошибка хода ТАРС. Задание отправлено Личности."
    assert all(e["request_id"] == "r4" and e["kind"] == "event" for e in events)
    assert "PRIVATE" not in json.dumps(events) and "SECRET" not in json.dumps(events)
    call["amend"] = True
    assert tc.turn_events(result)[-1]["text"] == "Ошибка хода ТАРС. Уточнение отправлено Личности."


def test_failed_turn_does_not_claim_a_draft_or_another_tool_was_sent() -> None:
    for call in (
        {"name": "personality_task", "status": "rejected", "reason": "needs_task_confirmation"},
        {"name": "personality_task", "status": "failed"},
        {"name": "other", "status": "done"},
        "personality_task",
    ):
        events = tc.turn_events({"ok": False, "tool_calls": [call]})
        assert events[-1]["text"] == "ошибка хода"


def test_turn_events_summary_becomes_reply_event() -> None:
    full = "**Prometheus:**\n- `cpu` — общий CPU\n- `up` — статус"
    evs = tc.turn_events({"request_id": "r3", "ok": True, "summary": f"  {full}  ", "tool_calls": []})
    assert len(evs) == 1
    assert evs[0]["kind"] == "reply" and evs[0]["text"] == full
    assert evs[0]["request_id"] == "r3"


def test_turn_events_reply_capped_not_cut_below_cap() -> None:
    evs = tc.turn_events({"ok": True, "summary": "а" * 9000, "tool_calls": []})
    assert len(evs[0]["text"]) == tc.MAX_REPLY_TEXT
    evs = tc.turn_events({"ok": True, "summary": "б" * 3000, "tool_calls": []})
    assert len(evs[0]["text"]) == 3000


def test_turn_events_empty_or_code_summary_has_no_reply() -> None:
    for summary in ("", "   ", None, "ok", "no_tool", "empty_input"):
        assert tc.turn_events({"ok": True, "summary": summary, "tool_calls": []}) == []
    # Код ошибки при ok=false — не ответ ТАРС.
    evs = tc.turn_events({"ok": False, "summary": "llm_error: X", "tool_calls": []})
    assert [e["kind"] for e in evs] == ["event"]
    assert tc.turn_events({"summary": "нет ok"}) == []
    assert tc.turn_events([]) == []


def test_turn_events_tolerate_junk_and_arrays() -> None:
    # tool_calls бывает не только list: строки, мусор, пустые имена.
    evs = tc.turn_events({"tool_calls": ("a", 5, {"name": ""}, {"name": "x" * 200}, None)})
    assert [e["text"] for e in evs] == ["tool: a", "tool: " + "x" * tc.MAX_TOOL_NAME]
    # ndarray/array.array не должны ронять разбор (в rclpy массивы не list).
    assert tc.turn_events({"tool_calls": array.array("i", [1, 2])}) == []


def test_relay_events_survives_broadcast_failure() -> None:
    sent: list[dict] = []
    logs: list[str] = []

    def broadcast(ev: dict) -> None:
        if ev["text"] == "tool: a":
            raise RuntimeError("ws down")
        sent.append(ev)

    evs = tc.turn_events({"tool_calls": [{"name": "a"}, {"name": "b"}]})
    tc.relay_events(evs, broadcast, logs.append)
    assert [e["text"] for e in sent] == ["tool: b"]
    assert len(logs) == 1 and "ws down" in logs[0]
