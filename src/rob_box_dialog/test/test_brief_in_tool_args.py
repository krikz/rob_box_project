"""Поручение на остановке в аргументах тула - на уровень действия, без повтора модели.

Сеанс владельца 16.12.2026 14:53:23Z (задание «кот Бегемот»): модель позвала ``navigate_to_waypoint`` прямым вызовом
тула с ``{"waypoint": "двести третья аудитория", "then": "представься котом Бегемотом, …"}``. Поля ``then`` в схеме
тула нет - ``bad_args`` «лишнее поле», повтор с нарушением, ответ на 1,7 с позже. Поручение - поле действия
(``knowledge.STOP_BRIEF_FIELD``), а не аргумент: разбор переносит его сам.
"""

import json

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import BRIEF_IN_ARGS, Invalid, parse, validate

TRIP = "navigate_to_waypoint"
#: Вызов модели из сеанса дословно.
LIVE = {"waypoint": "двести третья аудитория",
        "then": "представься котом Бегемотом, пошути и расскажи байку про Торгсин, задай людям вопрос и жди ответа"}
SLICE = ("speak_text", "memory_save", "memory_search", "get_current_time", "search_web", "play_animation", TRIP,
         "move_direction", kn.APPROACH_TOOL, "list_waypoints", kn.STOP_TOOL)


def _tool_call(name, args):
    return {"function": {"name": name, "arguments": json.dumps(args, ensure_ascii=False)}}


def test_the_live_direct_call_is_a_trip_with_a_brief():
    command = parse([_tool_call(TRIP, LIVE)])
    assert not isinstance(command, Invalid)
    [call] = command.actions
    assert dict(call.args) == {"waypoint": "двести третья аудитория"} and call.then == LIVE["then"]
    assert command.moved == (BRIEF_IN_ARGS,)
    assert not isinstance(validate(command, SLICE), Invalid), "раньше - bad_args «лишнее поле»"


def test_brief_inside_args_of_a_command_action_moves_too():
    command = parse({"actions": [{"tool": TRIP, "args": LIVE}]})
    [call] = command.actions
    assert call.then == LIVE["then"] and kn.STOP_BRIEF_FIELD not in call.args and command.moved == (BRIEF_IN_ARGS,)


def test_own_brief_of_the_action_wins():
    command = parse({"actions": [{"tool": TRIP, "args": LIVE, kn.STOP_BRIEF_FIELD: "поздоровайся"}]})
    [call] = command.actions
    assert call.then == "поздоровайся" and command.dropped == (BRIEF_IN_ARGS,) and command.moved == ()


def test_brief_beside_a_tool_that_is_not_a_trip_is_still_the_violation():
    """Перенос не делает поручение законным: у не-поездки его судит проверка остановки, как раньше."""
    command = parse([_tool_call("play_animation", {"animation": "happy", "then": "скажи привет"})])
    verdict = validate(command, SLICE)
    assert isinstance(verdict, Invalid) and verdict.reason == kn.VIOLATION_STOP_BRIEF


def test_args_without_a_brief_are_untouched():
    command = parse([_tool_call(TRIP, {"waypoint": "холл"})])
    [call] = command.actions
    assert dict(call.args) == {"waypoint": "холл"} and call.then is None and command.moved == ()
