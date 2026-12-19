"""Экран «ГОЛОВА»: доска задач /dialog/tasks — разбор, возраст вместо времени робота, рассылка (issue #5895)."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_quest.core import mind_feed as mf
from rob_box_quest.core import mind_tasks as mt

# Издатель доски на роботе (rob_box_voice, ядро 0.7.82, #5915): грузится файлом, без пакета — модуль чистый.
_ROBOT_BOARD = Path(__file__).resolve().parents[5] / "src/rob_box_voice/rob_box_voice/core/task_board.py"

T = 1797364700.0


def _board(**fields) -> str:
    payload = {
        "v": 1,
        "t": T,
        "agent": "personality",
        "route": {"task": "route", "steps": ["208", "деканат", "холл"], "statuses": ["done"], "since": T - 300},
        "acting": [{"tool": "navigate_to_waypoint", "cls": "action.motion", "since": T - 40}],
    }
    payload.update(fields)
    return json.dumps(payload, ensure_ascii=False)


def test_board_is_parsed_and_sent_with_ages() -> None:
    board, note = mt.parse_tasks(_board())
    assert note is None
    event = mt.tasks_event(board, received_at=T, now=T)
    assert event == {
        "type": "mind_tasks",
        "agent": "personality",
        "route": {"task": "route", "steps": ["208", "деканат", "холл"], "statuses": ["done"], "age_s": 300.0},
        "acting": [{"tool": "navigate_to_waypoint", "cls": "action.motion", "age_s": 40.0}],
        "ts_ms": int(T * 1000),
    }


def test_person_tool_on_board_keeps_label_other_tools_do_not() -> None:
    acting = [
        {"tool": "find_person", "cls": "action.motion", "since": T - 12, "label": "Пётр Сергеевич"},
        {"tool": "navigate_to_waypoint", "cls": "action.motion", "since": T - 5, "label": "деканат"},
        {"tool": "approach_person", "cls": "action.motion", "since": T - 3, "label": "строка\nвторая"},
    ]
    board, note = mt.parse_tasks(_board(route=None, acting=acting))
    assert note is None
    event = mt.tasks_event(board, received_at=T, now=T)
    assert event["acting"] == [
        {"tool": "find_person", "cls": "action.motion", "age_s": 12.0, "label": "Пётр Сергеевич"},
        {"tool": "navigate_to_waypoint", "cls": "action.motion", "age_s": 5.0},
        {"tool": "approach_person", "cls": "action.motion", "age_s": 3.0},
    ]


def test_idle_board_has_no_route_and_no_acting() -> None:
    board, note = mt.parse_tasks(_board(route=None, acting=[]))
    assert note is None
    event = mt.tasks_event(board, received_at=T, now=T)
    assert event["route"] is None
    assert event["acting"] == []


def test_ages_count_time_since_receipt_and_late_delivery() -> None:
    board, _ = mt.parse_tasks(_board())
    # Отправлено вошедшему позже через 60 с после приёма.
    assert mt.tasks_event(board, received_at=T, now=T + 60)["acting"][0]["age_s"] == 100.0
    # Защёлкнутый снимок пришёл консоли через 120 с после публикации (консоль перезапускалась).
    assert mt.tasks_event(board, received_at=T + 120, now=T + 120)["route"]["age_s"] == 420.0
    # Часы робота впереди консоли: опоздание не бывает отрицательным.
    assert mt.tasks_event(board, received_at=T - 5, now=T - 5)["acting"][0]["age_s"] == 40.0
    # Сбой часов: опоздание больше суток не досчитывается.
    late = mt.tasks_event(board, received_at=T + 10 * mt.MAX_LAG_S, now=T + 10 * mt.MAX_LAG_S)
    assert late["acting"][0]["age_s"] == 40.0 + mt.MAX_LAG_S


def test_bad_step_labels_and_statuses_keep_their_places() -> None:
    route = {"task": "route", "steps": ["208", "строка\nвторая", 7, "холл"], "statuses": ["done", "Не Код"], "since": T}
    board, note = mt.parse_tasks(_board(route=route))
    assert note is None
    assert board["route"]["steps"] == ["208", "", "", "холл"]
    assert board["route"]["statuses"] == ["done", ""]


def test_long_route_and_many_actions_are_capped() -> None:
    steps = [f"точка {index}" for index in range(40)]
    acting = [{"tool": f"tool_{index}", "cls": "query", "since": T} for index in range(20)]
    board, _ = mt.parse_tasks(
        _board(route={"task": "route", "steps": steps, "statuses": [], "since": T}, acting=acting)
    )
    assert len(board["route"]["steps"]) == mf.MAX_STEPS
    assert len(board["acting"]) == mt.MAX_ACTING


def test_actions_without_tool_or_time_are_dropped_with_a_note() -> None:
    acting = [
        {"tool": "navigate_to_waypoint", "cls": "action.motion", "since": T},
        {"tool": "rm -rf /", "since": T},
        {"tool": "say", "since": "вчера"},
        "мусор",
    ]
    board, note = mt.parse_tasks(_board(acting=acting))
    assert [item["tool"] for item in board["acting"]] == ["navigate_to_waypoint"]
    assert "3" in note


@pytest.mark.parametrize(
    "text",
    [
        "мусор",
        "[1, 2]",
        _board(v=2),
        _board(agent="кто-то там"),
        _board(t="сейчас"),
        _board(route="208"),
        _board(route={"task": "route", "steps": ["208"], "statuses": []}),
        _board(acting={"tool": "say"}),
    ],
)
def test_rejected_boards_have_a_note(text: str) -> None:
    board, note = mt.parse_tasks(text)
    assert board is None
    assert note


class _Relay:
    def __init__(self) -> None:
        self.sent: list[dict] = []
        self.warnings: list[str] = []
        self.sessions: list[str] = []
        self.clock = T
        self.relay = mf.MindRelay(
            self.sent.append,
            lambda: self.sessions,
            self.warnings.append,
            now=lambda: self.clock,
            tasks=mt.MindTasks(now=lambda: self.clock),
        )


def test_relay_sends_board_to_clients_and_to_late_joiners() -> None:
    box = _Relay()
    box.sessions = ["a"]
    box.relay.on_timer()
    assert box.sent == []  # ни событий, ни доски — слать нечего
    box.relay.on_tasks(SimpleNamespace(data=_board()))
    assert [event["type"] for event in box.sent] == ["mind_tasks"]
    box.relay.on_message(
        SimpleNamespace(
            data=json.dumps({"v": 1, "t": T, "agent": "personality", "turn": "t1", "kind": "user", "text": "в 208"})
        )
    )
    box.sent.clear()
    box.clock += 30.0
    box.sessions = ["a", "b"]
    box.relay.on_timer()
    # Вошедшему: сначала события, потом доска — на сейчас.
    assert [event["type"] for event in box.sent] == ["mind_snapshot", "mind_tasks"]
    assert box.sent[1]["acting"][0]["age_s"] == 70.0
    assert box.warnings == []


def test_bad_board_is_noted_once_and_not_sent() -> None:
    box = _Relay()
    for _ in range(3):
        box.relay.on_tasks(SimpleNamespace(data="мусор"))
    assert box.sent == []
    assert len(box.warnings) == 1
    assert "/dialog/tasks" in box.warnings[0]


def test_relay_without_board_ignores_the_topic() -> None:
    sent: list[dict] = []
    relay = mf.MindRelay(sent.append, lambda: ["a"], lambda _text: None, now=lambda: T)
    relay.on_tasks(SimpleNamespace(data=_board()))
    relay.on_timer()
    assert sent == []



def test_route_goal_passes_with_its_own_fields_only() -> None:
    """Цель маршрута (#6270, ядро 0.7.163): у маршрута доски — ``goal`` с полями ленты; вошедший посреди маршрута
    клиент видит цель сразу, а не после следующей продажи."""
    route = {
        "task": "route",
        "steps": ["столовая", "холл"],
        "statuses": ["done"],
        "since": T - 60,
        "goal": {"kind": "sell", "target": 3, "item": "газета", "done": 1, "secret": "x"},
    }
    board, note = mt.parse_tasks(_board(route=route))
    assert note is None
    event = mt.tasks_event(board, received_at=T, now=T)
    assert event["route"]["goal"] == {"kind": "sell", "target": 3, "item": "газета", "done": 1}


@pytest.mark.parametrize(
    "bad", ["продай три", {"target": 3}, {"kind": "sell", "target": 0}, {"kind": "Sell!", "target": 3}]
)
def test_broken_route_goal_is_left_out_not_the_route(bad) -> None:
    route = {"task": "route", "steps": ["столовая"], "statuses": [], "since": T - 5, "goal": bad}
    board, note = mt.parse_tasks(_board(route=route))
    assert note is None
    event = mt.tasks_event(board, received_at=T, now=T)
    assert event["route"]["steps"] == ["столовая"] and "goal" not in event["route"]


@pytest.mark.skipif(not _ROBOT_BOARD.exists(), reason="нет исходника доски робота")
def test_contract_with_robot_board() -> None:
    """Всё, что публикует доска робота (rob_box_voice/core/task_board.py), консоль принимает без замечаний."""
    spec = importlib.util.spec_from_file_location("robot_task_board", _ROBOT_BOARD)
    robot = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(robot)
    published: list[str] = []
    clock = [T]
    board = robot.TaskBoard(published.append, "personality", clock=lambda: clock[0])
    board.feed("chain", "t1", {"phase": "plan", "task": "route", "steps": ["208", "деканат"]})
    clock[0] += 5
    board.feed("action", "t1", {"tool": "navigate_to_waypoint", "status": "pending", "cls": "action.motion"})
    clock[0] += 60
    board.feed("chain", "t1", {"phase": "step", "n": 1, "status": "done"})
    board.feed("action", "t1", {"tool": "navigate_to_waypoint", "status": "done"})
    board.feed("chain", "t1", {"phase": "end", "statuses": ["done", "done"]})
    assert len(published) == 5
    events = []
    for message in published:
        parsed, note = mt.parse_tasks(message)
        assert parsed is not None, (message, note)
        assert note is None, (message, note)
        events.append(mt.tasks_event(parsed, received_at=clock[0], now=clock[0]))
    assert events[1]["route"] == {"task": "route", "steps": ["208", "деканат"], "statuses": [], "age_s": 65.0}
    assert events[1]["acting"] == [{"tool": "navigate_to_waypoint", "cls": "action.motion", "age_s": 60.0}]
    assert events[2]["route"]["statuses"] == ["done"]
    assert events[3]["acting"] == []
    assert events[4]["route"] is None
    assert robot.TOPIC == mt.TOPIC
    # Цель маршрута (#6270) и счёт хода «куда ещё» — без замечаний.
    published.clear()
    goal = {"kind": "sell", "target": 3, "item": "газета"}
    board.feed("chain", "t2", {"phase": "plan", "task": "route", "steps": ["столовая", "холл"], "goal": goal})
    board.feed("chain", "t2", {"phase": "goal", "goal": {**goal, "done": 1}})
    board.feed("user", "g1", {"source": "goal"})
    board.feed("chain", "g1", {"phase": "plan", "task": "route", "steps": ["библиотека", "холл"], "goal": goal})
    goals = []
    for message in published:
        parsed, note = mt.parse_tasks(message)
        assert parsed is not None and note is None, (message, note)
        goals.append(mt.tasks_event(parsed, received_at=clock[0], now=clock[0])["route"]["goal"])
    assert goals == [goal, {**goal, "done": 1}, {**goal, "done": 1}]
