"""Стоп навигации перед поездкой в одной команде - поездка, а не два действия класса (rob_box_project#5862).

Стенд этажа 15.12.2026 (ядро 0.7.71, ``voice-assistant`` ``dev-476b28f``): робот стоит после «Робот, стой», человек
говорит «Робот, едь в холл». Модель ответила стопом и поездкой одной командой (``LIVE_FIRST``), валидатор отбил пару
``single_action_class`` (два действия ``action.motion``), повтор вернул один ``stop_navigation`` со словами, «спасение»
исполнило стоп: «Я и так стою.», поездки нет. Новая цель Nav2 сама вытесняет идущую (``knowledge.NAV_PREEMPTED``,
#5632), поэтому стоп перед поездкой лишний - его выбрасывает валидатор, как стоп сета перед стартом сета (#4347).
"""

from rob_box_core.tool_catalog import TOOL_CATALOG
from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Invalid, parse, validate

ALL = [t.name for t in TOOL_CATALOG]
#: Первая попытка модели в журнале стенда 11:18:48Z (``verdict=invalid:single_action_class detail='action.motion'``).
LIVE_FIRST = ('{"speech": "Стою, не двигаюсь. Еду в холл.", "actions": [{"tool": "stop_navigation"}, '
              '{"tool": "navigate_to_waypoint", "args": {"waypoint": "холл"}}]}')


def _tools(cmd):
    return [a.tool for a in cmd.actions]


def test_the_live_stop_plus_trip_is_a_trip():
    cmd = validate(parse(LIVE_FIRST), ALL)
    assert not isinstance(cmd, Invalid), cmd
    assert _tools(cmd) == ["navigate_to_waypoint"]
    assert cmd.actions[0].args["waypoint"] == "холл"
    assert "actions[0].stop_navigation.stop" in cmd.dropped


def test_stop_plus_trip_by_coordinates_is_a_trip_too():
    raw = ('{"actions": [{"tool": "stop_navigation"}, '
           '{"tool": "navigate_to_coordinates", "args": {"x": 1.0, "y": 2.0}}]}')
    cmd = validate(parse(raw), ALL)
    assert not isinstance(cmd, Invalid), cmd
    assert _tools(cmd) == ["navigate_to_coordinates"]


def test_every_late_spoken_trip_replaces_the_stop():
    assert set(kn.TRIP_REPLACES_STOP) == set(kn.LATE_SPOKEN_TOOLS)
    assert kn.STOP_TOOL not in kn.TRIP_REPLACES_STOP


def test_a_trip_before_the_stop_is_not_touched():
    """Поездка, а потом стоп - не замена: пара по-прежнему два действия класса."""
    raw = ('{"actions": [{"tool": "navigate_to_waypoint", "args": {"waypoint": "холл"}}, '
           '{"tool": "stop_navigation"}]}')
    cmd = validate(parse(raw), ALL)
    assert isinstance(cmd, Invalid) and cmd.reason == "single_action_class", cmd


def test_a_lone_stop_stays_a_stop():
    cmd = validate(parse('{"actions": [{"tool": "stop_navigation"}]}'), ALL)
    assert not isinstance(cmd, Invalid), cmd
    assert _tools(cmd) == ["stop_navigation"] and not cmd.dropped


def test_a_stop_before_move_direction_is_kept():
    """Метр вперёд цель Nav2 не вытесняет: стоп перед ним не выбрасывается, пара - два действия класса."""
    raw = ('{"actions": [{"tool": "stop_navigation"}, '
           '{"tool": "move_direction", "args": {"direction": "вперёд", "distance": 1.0}}]}')
    cmd = validate(parse(raw), ALL)
    assert isinstance(cmd, Invalid) and cmd.reason == "single_action_class", cmd
