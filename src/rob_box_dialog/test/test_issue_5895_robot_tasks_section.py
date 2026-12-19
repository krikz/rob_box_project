"""Раздел ``robot_tasks`` снимка хода ТАРС: что делает Личность робота сейчас (rob_box_project#5895).

Слово владельца 15.12.2026 16:08Z: «тарса попросил вывести текущие задачи». ТАРС ответил «Списка задач у меня нет — ни
очереди, ни планировщика» (журнал `avatar-supervisor` 15:52:41Z): маршрут Личности ему не виден. Данные собирает хост ТАРС
по ленте Личности; ядро даёт раздел снимка и правило промпта оператора.
"""

from rob_box_dialog import knowledge as kn
from rob_box_dialog import prompts as pr
from rob_box_dialog.context import build_context

TASKS = {"route": {"task": "route", "steps": ["столовая", "аудитория 101", "холл"], "done": 1, "next": "аудитория 101"},
         "acting": [{"tool": "navigate_to_waypoint", "cls": "action.motion", "for_s": 12}]}


def test_robot_tasks_is_a_section_right_after_the_trip():
    order = kn.CONTEXT_SECTIONS
    assert order.index("trip") + 1 == order.index("robot_tasks") < order.index("providers")


def test_the_section_is_rendered_as_data_and_skipped_when_empty():
    text = build_context({"robot_tasks": TASKS})
    assert "<robot_tasks>" in text and "аудитория 101" in text and "navigate_to_waypoint" in text
    assert "<robot_tasks>" in build_context({"robot_tasks": {"idle": True}})
    assert "<robot_tasks>" not in build_context({"robot_tasks": None, "providers": ["llm: ok"]})


def test_the_operator_rules_tell_where_the_tasks_are_and_what_no_section_means():
    rules = pr.operator_rules(pr.neutral_operator_persona())
    assert "`robot_tasks`" in rules
    assert "Раздела нет" in rules and "не выдумывай" in rules
