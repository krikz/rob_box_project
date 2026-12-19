"""Доска задач Личности (#5895, часть 2): что робот делает сейчас — по событиям хода; раздел ``robot_tasks`` для ТАРС.

Слово владельца 15.12.2026 16:08Z: «тарса попросил вывести текущие задачи» — ТАРС ответил «Списка задач у меня нет»
(журнал `avatar-supervisor` 15:52:41Z). Маршрут — как на показе «ГОЛОВЫ» 15.12 19:57Z: столовая → аудитория 101 → холл.
"""

import ast
import json
from pathlib import Path

from rob_box_voice.core import task_board
from rob_box_voice.core.mind_feed import MindFeed
from rob_box_voice.core.task_board import ACTING_TTL_S, Latest, TaskBoard, parse, section

STEPS = ["столовая", "аудитория 101", "холл"]
PKG = Path(__file__).resolve().parents[3]


class Clock:
    def __init__(self, now=1000.0):
        self.now = now

    def __call__(self):
        return self.now


def _board(clock=None):
    sent = []
    return TaskBoard(sent.append, clock=clock or Clock()), sent


def _plan(board, turn="t1"):
    board.feed("chain", turn, {"phase": "plan", "task": "route", "steps": STEPS})


def test_the_plan_is_on_the_board_and_the_first_point_is_next():
    clock = Clock()
    board, sent = _board(clock)
    _plan(board)
    clock.now += 12
    tasks = section(json.loads(sent[-1]), clock.now)
    assert tasks == {"route": {"task": "route", "steps": STEPS, "done": 0, "next": "столовая", "for_s": 12}}


def test_each_step_moves_the_route_on_and_the_end_clears_it():
    board, sent = _board()
    _plan(board)
    board.feed("chain", "t1", {"phase": "step", "n": 1, "tool": "navigate_to_waypoint", "place": "столовая",
                               "status": "done"})
    assert section(json.loads(sent[-1]), 1000.0)["route"]["next"] == "аудитория 101"
    board.feed("chain", "t1", {"phase": "end", "statuses": ["done", "done", "done"]})
    assert json.loads(sent[-1])["route"] is None
    assert section(json.loads(sent[-1]), 1000.0) == {"idle": True}


def test_steps_of_another_turn_do_not_move_the_route():
    board, _sent = _board()
    _plan(board)
    board.feed("chain", "t9", {"phase": "step", "status": "done"})
    board.feed("chain", "t9", {"phase": "end"})
    assert board.snapshot()["route"]["statuses"] == []


def test_a_promised_trip_is_in_work_until_its_outcome_comes_late():
    clock = Clock()
    board, sent = _board(clock)
    board.feed("action", "t2", {"tool": "navigate_to_waypoint", "status": "pending", "cls": "action.motion"})
    clock.now += 30
    assert section(json.loads(sent[-1]), clock.now)["acting"] == [
        {"tool": "navigate_to_waypoint", "cls": "action.motion", "for_s": 30}]
    board.feed("action", "t2", {"tool": "navigate_to_waypoint", "status": "done", "cls": "action.motion", "late": True})
    assert json.loads(sent[-1])["acting"] == []


def test_an_outcome_without_a_promise_changes_nothing_and_sends_nothing_new():
    board, sent = _board()
    board.feed("action", "t3", {"tool": "list_waypoints", "status": "done", "cls": "query"})
    board.feed("action", "t3", {"tool": "list_waypoints", "status": "done", "cls": "query"})
    assert len(sent) == 1 and json.loads(sent[0])["acting"] == []


def test_a_promise_without_an_outcome_is_dropped_after_the_ttl():
    clock = Clock()
    board, sent = _board(clock)
    board.feed("action", "t4", {"tool": "navigate_to_waypoint", "status": "pending", "cls": "action.motion"})
    clock.now += ACTING_TTL_S + 1
    board.flush()
    assert json.loads(sent[-1])["acting"] == []


def test_the_person_of_a_meeting_tool_is_on_the_board_and_in_the_tars_section():
    """Ядро 0.7.153: ``label`` у ``find_person`` - имя человека. Доска держит его в ``acting``, ТАРС видит, к кому
    робот едет (не просто «ищу», а «ищу Петра Сергеевича»). У действия без имени поля нет, как раньше."""
    clock = Clock()
    board, sent = _board(clock)
    board.feed("action", "t8", {"tool": "find_person", "status": "pending", "cls": "action.motion",
                                "label": "Пётр Сергеевич"})
    board.feed("action", "t8", {"tool": "navigate_to_waypoint", "status": "pending", "cls": "action.motion"})
    clock.now += 7
    snapshot = json.loads(sent[-1])
    assert [item.get("label") for item in snapshot["acting"]] == ["Пётр Сергеевич", None]
    assert section(snapshot, clock.now)["acting"] == [
        {"tool": "find_person", "cls": "action.motion", "for_s": 7, "label": "Пётр Сергеевич"},
        {"tool": "navigate_to_waypoint", "cls": "action.motion", "for_s": 7}]


def test_a_long_name_is_cut_like_every_name_on_the_board():
    board, sent = _board()
    board.feed("action", "t9", {"tool": "find_person", "status": "pending", "cls": "action.motion",
                                "label": "я" * 500})
    assert len(json.loads(sent[-1])["acting"][0]["label"]) == task_board.NAME_MAX


def test_other_kinds_do_not_touch_the_board():
    board, sent = _board()
    board.feed("user", "t5", {"source": "voice"})
    board.feed("turn", "t5", {"status": "done"})
    assert sent == []


def test_a_failed_publish_is_retried_on_the_next_change():
    calls = []

    def flaky(message):
        calls.append(message)
        if len(calls) == 1:
            raise RuntimeError("нет транспорта")

    board = TaskBoard(flaky, clock=Clock())
    _plan(board)
    board.flush()
    assert len(calls) == 2 and json.loads(calls[1])["route"]["steps"] == STEPS


def test_the_mind_feed_hands_the_turn_events_to_the_board():
    board, sent = _board()
    mind = MindFeed([].append, "personality", board=board)
    mind.write("chain", turn_id="t6", epoch=0, agent="personality", text="Еду: столовая, аудитория 101, холл.",
               data={"phase": "plan", "task": "route", "steps": STEPS})
    assert json.loads(sent[-1])["route"]["steps"] == STEPS


def test_a_broken_board_does_not_break_the_feed():
    class Broken:
        def feed(self, *_args):
            raise RuntimeError("доска упала")

    logs, published = [], []
    mind = MindFeed(published.append, "personality", log=logs.append, board=Broken())
    mind.write("action", turn_id="t7", epoch=0, agent="personality", data={"tool": "say", "status": "done"})
    assert len(published) == 1 and "доска задач" in logs[0]


def test_the_tars_side_keeps_the_last_valid_snapshot():
    latest = Latest(clock=Clock(1010.0))
    assert latest.section() is None, "ленты нет - раздела нет: ТАРС скажет «данных нет»"
    board, sent = _board()
    _plan(board)
    latest.on_message(type("Msg", (), {"data": sent[-1]})())
    latest.on_message(type("Msg", (), {"data": "не JSON"})())
    assert latest.section()["route"]["next"] == "столовая"
    assert parse(json.dumps({"v": 99})) is None


def test_dialog_node_publishes_the_board_latched_and_feeds_it_from_the_mind_feed():
    tree = ast.parse((PKG / "rob_box_voice" / "dialog_node.py").read_text(encoding="utf-8"))
    publisher = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "_tasks_publisher")
    create = next(n for n in ast.walk(publisher) if isinstance(n, ast.Call) and getattr(n.func, "attr", "") == "create_publisher")
    assert ast.unparse(create.args[1]) == "task_board.TOPIC" and ast.unparse(create.args[2]) == "_LATCHED"
    feeds = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and ast.unparse(n.func) == "mind_feed.MindFeed"]
    assert any(k.arg == "board" and ast.unparse(k.value) == "self._tasks" for n in feeds for k in n.keywords)


def test_the_topic_is_the_one_the_tars_side_reads():
    assert task_board.TOPIC == "/dialog/tasks"


def test_a_fresh_board_tells_idle_on_the_first_flush():
    """Старт ``dialog_node``: доска сразу шлёт «задач нет» (защёлкнутая) - ТАРС до первого события личности видит
    ``idle``, а не отсутствие раздела («данных нет»)."""
    board, sent = _board()
    board.flush()
    assert len(sent) == 1 and section(json.loads(sent[0]), 1000.0) == {"idle": True}
    board.flush()
    assert len(sent) == 1, "без перемен второй раз не шлёт"


def test_dialog_node_sends_the_first_snapshot_at_start():
    tree = ast.parse((PKG / "rob_box_voice" / "dialog_node.py").read_text(encoding="utf-8"))
    flushes = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and ast.unparse(n.func) == "self._tasks.flush"]
    assert flushes, "dialog_node должен сразу отправить снимок доски"


GOAL = {"kind": "sell", "target": 3, "item": "газета"}


def test_the_route_goal_and_its_count_are_on_the_board_and_in_the_tars_section():
    """Цель маршрута (#6270, ядро 0.7.163): у маршрута доски - цель со счётом. Мостик, открытый посреди маршрута
    (план уже выпал из последних событий ленты), видит цель сразу, а ТАРС знает, сколько продано."""
    clock = Clock()
    board, sent = _board(clock)
    board.feed("chain", "t1", {"phase": "plan", "task": "route", "steps": STEPS, "goal": GOAL})
    assert json.loads(sent[-1])["route"]["goal"] == GOAL
    board.feed("chain", "t1", {"phase": "goal", "goal": {**GOAL, "done": 2}})
    board.feed("chain", "t9", {"phase": "goal", "goal": {**GOAL, "done": 3}})
    snapshot = json.loads(sent[-1])
    assert snapshot["route"]["goal"] == {**GOAL, "done": 2}, "счёт чужой вереницы маршрут не трогает"
    assert section(snapshot, clock.now)["route"]["goal"] == {**GOAL, "done": 2}


def test_a_route_without_a_goal_has_no_goal_field():
    board, sent = _board()
    _plan(board)
    board.feed("chain", "t1", {"phase": "goal", "goal": "продай три"})
    assert "goal" not in json.loads(sent[-1])["route"]
    assert "goal" not in section(json.loads(sent[-1]), 1000.0)["route"]


def test_the_plan_of_the_where_else_turn_keeps_the_count_of_the_route_it_replaces():
    """Ход «куда ещё» (ядро 0.7.165): его план несёт цель без счёта, а продолжает счёт прежней вереницы. Доска берёт
    счёт у маршрута, который этот план сменил; новая цель после законченной - с нуля, у обычного хода - без счёта."""
    board, sent = _board()
    board.feed("chain", "t1", {"phase": "plan", "task": "route", "steps": STEPS, "goal": GOAL})
    board.feed("chain", "t1", {"phase": "goal", "goal": {**GOAL, "done": 1}})
    board.feed("user", "g1", {"source": "goal"})
    board.feed("chain", "g1", {"phase": "plan", "task": "route", "steps": ["библиотека", "холл"], "goal": GOAL})
    assert json.loads(sent[-1])["route"]["goal"] == {**GOAL, "done": 1}
    board.feed("chain", "g1", {"phase": "end", "statuses": ["done", "done"]})
    board.feed("chain", "t2", {"phase": "plan", "task": "route", "steps": STEPS, "goal": GOAL})
    assert json.loads(sent[-1])["route"]["goal"] == GOAL, "новая цель - без счёта прежней"


def test_a_broken_goal_is_left_out_and_long_names_are_cut():
    board, sent = _board()
    for bad in ({"target": 3}, {"kind": "sell"}, {"kind": "sell", "target": 0}, {"kind": "sell", "target": True}):
        board.feed("chain", "t1", {"phase": "plan", "task": "route", "steps": STEPS, "goal": bad})
        assert "goal" not in json.loads(sent[-1])["route"], bad
    board.feed("chain", "t1", {"phase": "plan", "task": "route", "steps": STEPS,
                               "goal": {**GOAL, "item": "г" * 500, "secret": 1}})
    goal = json.loads(sent[-1])["route"]["goal"]
    assert len(goal["item"]) == task_board.NAME_MAX and "secret" not in goal


def test_the_where_else_reply_alone_sends_nothing():
    board, sent = _board()
    board.feed("user", "g1", {"source": "goal"})
    assert sent == []
