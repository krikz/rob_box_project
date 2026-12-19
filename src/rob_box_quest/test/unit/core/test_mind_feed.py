"""Экран «ГОЛОВА»: разбор /dialog/mind и рассылка событий клиентам мостика (issue #5895)."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_quest.core import mind_feed as mf

# Издатель ленты на роботе (rob_box_voice, #5901): грузится файлом, без пакета — модуль чистый.
_ROBOT_FEED = Path(__file__).resolve().parents[5] / "src/rob_box_voice/rob_box_voice/core/mind_feed.py"
# Настоящая лента: прогон коммивояжёра на стенде HIL 15.12.2026 (тот же файл проигрывает тест экрана мостика).
_DEMO_FEED = Path(__file__).resolve().parents[3] / "webxr_client/tests/fixtures/mind_feed_demo_20261215.jsonl"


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
    for kind in ("heard", "user", "speech", "chain"):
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


def test_person_tool_label_passes_other_tools_label_does_not() -> None:
    # Стенд 18.12.2026: «доложи Петру Сергеевичу…» → один find_person без вереницы; мостик знал тул, но не человека.
    event, note = _parse(
        kind="action",
        data={"tool": "find_person", "status": "start", "cls": "action.motion", "label": "  Пётр   Сергеевич "},
    )
    assert note is None
    assert event["data"] == {"tool": "find_person", "status": "start", "cls": "action.motion", "label": "Пётр Сергеевич"}
    for tool in sorted(mf.PERSON_TOOLS):
        event, _ = _parse(kind="action", data={"tool": tool, "status": "start", "label": "Маша"})
        assert event["data"]["label"] == "Маша", tool
    # У прочих тулов подпись — их параметр: не идёт и мусором не считается (замечания нет).
    event, note = _parse(kind="action", data={"tool": "navigate_to_waypoint", "status": "start", "label": "деканат"})
    assert note is None
    assert event["data"] == {"tool": "navigate_to_waypoint", "status": "start"}
    event, note = _parse(kind="action", data={"tool": "say", "status": "start", "label": "key=sk-123\nсекрет"})
    assert note is None
    assert "label" not in event["data"]


def test_person_tool_bad_label_is_dropped_whole() -> None:
    for bad in ("строка\nвторая", "я" * (mf.MAX_LABEL + 1), 7):
        event, note = _parse(kind="action", data={"tool": "find_person", "status": "start", "label": bad})
        assert event["data"] == {"tool": "find_person", "status": "start"}, bad
        assert "отброшено" in note


def test_command_tools_are_names_without_params() -> None:
    event, note = _parse(
        kind="command",
        data={"valid": True, "provider": "DeepSeek/v4", "tools": ["navigate_to", "say(привет)", 5, "x" * 60]},
    )
    assert note is None
    assert event["data"] == {"valid": True, "provider": "DeepSeek/v4", "tools": ["navigate_to"]}


def test_command_kind_of_a_performance_is_a_code() -> None:
    """Ядро 0.7.187: ``perform`` у ``command`` — вид выступления кодом (``song``, ``rap``, ``tale``, ``poem``).
    На шлем идёт код, слова — у клиента; текст вместо кода отбрасывается целиком, решение остаётся."""
    event, note = _parse(kind="command", data={"valid": True, "provider": "deepseek", "tools": [], "perform": "song"})
    assert note is None
    assert event["data"] == {"valid": True, "provider": "deepseek", "tools": [], "perform": "song"}
    event, note = _parse(kind="command", data={"valid": True, "tools": ["say_aloud"], "perform": "Песня про лето"})
    assert event["data"] == {"valid": True, "tools": ["say_aloud"]}
    assert "отброшено" in note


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


def test_empty_values_are_absent_not_garbage() -> None:
    # Ядро шлёт reason=None у годной команды и place="" у шага без точки — это не повод для замечания.
    event, note = _parse(kind="command", data={"valid": True, "reason": None, "provider": "deepseek", "tools": []})
    assert note is None
    assert event["data"] == {"valid": True, "provider": "deepseek", "tools": []}


def test_chain_plan_step_end() -> None:
    plan, note = _parse(
        kind="chain",
        text="Сначала двести восьмая, потом деканат.",
        data={"phase": "plan", "task": "route", "steps": ["208", "деканат", "x" * 80, 7]},
    )
    assert note is None
    assert plan["text"] == "Сначала двести восьмая, потом деканат."
    assert plan["data"] == {"phase": "plan", "task": "route", "steps": ["208", "деканат"]}
    step, note = _parse(
        kind="chain", data={"phase": "step", "n": 1, "tool": "navigate_to_waypoint", "place": "", "status": "done"}
    )
    assert note is None
    assert step["data"] == {"phase": "step", "n": 1, "tool": "navigate_to_waypoint", "status": "done"}
    end, note = _parse(
        kind="chain",
        text="Объехал обе.",
        data={"phase": "end", "statuses": ["done", "timeout", "Сбой: key=1"], "stopped": False, "timed_out": False},
    )
    assert note is None
    assert end["data"] == {"phase": "end", "statuses": ["done", "timeout"], "stopped": False, "timed_out": False}
    bad, note = _parse(kind="chain", data={"phase": "step", "place": "строка\nвторая"})
    assert bad["data"] == {"phase": "step"}
    assert "отброшено" in note


def test_chain_route_goal_and_handover() -> None:
    """Цель маршрута (#6270, ядро 0.7.163–0.7.165): ``goal`` объектом своих полей у плана, счёта и итога, ``handed``
    у итога вереницы, что отдала цель ходу «куда ещё»; статусы шага ``goal_met``/``goal_more`` — коды."""
    goal = {"kind": "sell", "target": 3, "item": "газета"}
    plan, note = _parse(
        kind="chain", data={"phase": "plan", "task": "route", "steps": ["столовая", "холл"], "goal": goal}
    )
    assert note is None
    assert plan["data"]["goal"] == goal
    count, note = _parse(kind="chain", data={"phase": "goal", "goal": {**goal, "done": 2, "secret": "x"}})
    assert note is None
    assert count["data"] == {"phase": "goal", "goal": {**goal, "done": 2}}, "лишние поля цели не идут"
    met, note = _parse(kind="chain", data={"phase": "step", "n": 2, "place": "холл", "status": "goal_met"})
    assert note is None and met["data"]["status"] == "goal_met"
    end, note = _parse(
        kind="chain",
        data={"phase": "end", "statuses": ["done"], "stopped": False, "timed_out": False, "handed": True,
              "goal": {**goal, "done": 1, "item": None}},
    )
    assert note is None
    assert end["data"]["handed"] is True
    assert end["data"]["goal"] == {"kind": "sell", "target": 3, "done": 1}, "пустой предмет — просто без поля"


@pytest.mark.parametrize(
    "bad",
    [
        "продай три",
        {"target": 3},
        {"kind": "sell"},
        {"kind": "sell", "target": 0},
        {"kind": "sell", "target": True},
        {"kind": "Продажа", "target": 3},
        {"kind": "sell", "target": 3, "done": -1},
        {"kind": "sell", "target": 3, "item": "строка\nвторая"},
        {"kind": "sell", "target": 3, "item": "г" * 61},
    ],
)
def test_broken_goal_is_dropped_whole(bad) -> None:
    event, note = _parse(kind="chain", data={"phase": "goal", "goal": bad})
    assert event["data"] == {"phase": "goal"}
    assert "отброшено" in note



def test_action_guest_count_of_the_turn_to_people() -> None:
    """Ядро 0.7.183: у итога ``face_group`` — ``group`` {seen, expected} целыми; негодный — отбрасывается целиком."""
    event, note = _parse(
        kind="action", data={"tool": "face_group", "status": "ok", "group": {"seen": 1, "expected": 2, "x": 5}}
    )
    assert note is None
    assert event["data"]["group"] == {"seen": 1, "expected": 2}, "лишние поля не идут"
    event, note = _parse(
        kind="action", data={"tool": "face_group", "status": "ok", "group": {"seen": 2, "expected": None}}
    )
    assert note is None and event["data"]["group"] == {"seen": 2, "expected": None}
    for bad in ({"expected": 2}, {"seen": -1}, {"seen": 1, "expected": 0}, {"seen": "1"}, "1 из 2"):
        event, note = _parse(kind="action", data={"tool": "face_group", "status": "ok", "group": bad})
        assert "group" not in event["data"] and "отброшено" in note, bad


def test_turn_summary_keeps_provider_and_reason_code() -> None:
    event, note = _parse(kind="turn", data={"llm_provider": "deepseek", "reason": "no_answer", "status": "failed"})
    assert note is None
    assert event["data"] == {"llm_provider": "deepseek", "reason": "no_answer", "status": "failed"}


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
        {"kind": "plan"},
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


@pytest.mark.skipif(not _ROBOT_FEED.exists(), reason="нет исходника ленты робота")
def test_contract_with_robot_feed() -> None:
    """Всё, что издаёт лента робота (rob_box_voice/core/mind_feed.py), консоль принимает без замечаний."""
    spec = importlib.util.spec_from_file_location("robot_mind_feed", _ROBOT_FEED)
    robot = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(robot)
    samples = [
        ("user", "t1", "personality", "отвези меня в 208-ю", {"source": "voice", "lang": "ru"}),
        (
            "command",
            "t1",
            "personality",
            "",
            {"provider": "deepseek", "valid": True, "reason": None, "tools": ["navigate_to_waypoint"]},
        ),
        ("command", "t2", "operator", "", {"provider": "deepseek", "valid": False, "reason": "no_speech", "tools": []}),
        ("action", "t1", "personality", "", {"tool": "navigate_to_waypoint", "status": "pending", "cls": "action.nav"}),
        ("action", "t1", "personality", "", {"tool": "navigate_to_waypoint", "status": "timeout", "reason": "timeout"}),
        ("speech", "t1", "personality", "Еду.", {"speech_id": "s-1"}),
        (
            "turn",
            "t1",
            "personality",
            "",
            {
                "stage": "done",
                "status": "ok",
                "latency_ms": 1834.2,
                "llm_calls": 2,
                "llm_provider": "deepseek",
                "tokens": 640,
                "source": "voice",
            },
        ),
        (
            "chain",
            "t1",
            "personality",
            "Сначала 208-я.",
            {"phase": "plan", "task": "route", "steps": ["208", "деканат"]},
        ),
        (
            "chain",
            "t1",
            "personality",
            "",
            {"phase": "step", "n": 1, "tool": "navigate_to_waypoint", "place": "208", "status": "done"},
        ),
        (
            "chain",
            "t1",
            "personality",
            "Объехал.",
            {"phase": "end", "statuses": ["done", "done"], "stopped": False, "timed_out": False},
        ),
        (
            "chain",
            "t1",
            "personality",
            "Пошёл продавать газеты.",
            {
                "phase": "plan",
                "task": "route",
                "steps": ["столовая", "холл"],
                "goal": {"kind": "sell", "target": 3, "item": "газета"},
            },
        ),
        (
            "chain",
            "t1",
            "personality",
            "",
            {"phase": "goal", "goal": {"kind": "sell", "target": 3, "item": "газета", "done": 1}},
        ),
        (
            "chain",
            "t1",
            "personality",
            "",
            {"phase": "step", "n": 2, "tool": "navigate_to_waypoint", "place": "холл", "status": "goal_more"},
        ),
        (
            "chain",
            "t1",
            "personality",
            "",
            {
                "phase": "end",
                "statuses": ["done"],
                "stopped": False,
                "timed_out": False,
                "handed": True,
                "goal": {"kind": "sell", "target": 3, "item": "газета", "done": 1},
            },
        ),
        (
            "user",
            "g1",
            "personality",
            "[цель маршрута не выполнена: продать 3 (газета), сделано 1. Уже был: столовая.]",
            {"source": "goal"},
        ),
        (
            "action",
            "t1",
            "personality",
            "",
            {"tool": "face_group", "status": "done", "cls": "action.motion", "group": {"seen": 1, "expected": 2}},
        ),
        # Ядро 0.7.187: команда с выступлением — его вид кодом.
        (
            "command",
            "t3",
            "personality",
            "",
            {"provider": "deepseek", "valid": True, "reason": None, "tools": [], "perform": "song"},
        ),
        ("heard", "", "personality", "чай будешь?", {"reason": "no_wake"}),
    ]
    for kind, turn, agent, said, data in samples:
        message = robot.event(kind, turn, agent, said, data, 1797353562.5)
        event, note = mf.parse_mind(message)
        assert event is not None, (kind, note)
        assert note is None, (kind, note)
        if "perform" in data:
            assert event["data"]["perform"] == data["perform"], "вид выступления доходит от ядра до шлема"
    assert set(robot.kinds()) == set(mf.KINDS)


@pytest.mark.skipif(not _DEMO_FEED.exists(), reason="нет записи прогона")
def test_real_feed_of_the_stand_run_passes_without_notes() -> None:
    """21 сообщение `/dialog/mind` прогона 15.12 19:57–20:02Z: консоль принимает всё без замечаний."""
    rows = [json.loads(line) for line in _DEMO_FEED.read_text(encoding="utf-8").splitlines() if line.strip()]
    assert len(rows) == 21
    events = []
    for row in rows:
        event, note = mf.parse_mind(json.dumps(row["message"], ensure_ascii=False))
        assert event is not None, row
        assert note is None, (row, note)
        events.append(event)
    plan = next(e for e in events if e["kind"] == "chain" and e["data"]["phase"] == "plan")
    assert plan["data"]["steps"] == ["столовая", "аудитория 101", "холл"]
    end = events[-1]
    assert end["data"] == {"phase": "end", "statuses": ["done", "done", "done"], "stopped": False, "timed_out": False}
    stop_reply = next(e for e in events if e["kind"] == "user" and e["data"].get("source") == "stop_reply")
    assert stop_reply["text"] == "А почём?"
