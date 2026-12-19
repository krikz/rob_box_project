"""Задание личности - готовый сценарий с ролью (#5917, сообщения владельца в TG 16.12.2026 12:49Z и 12:52Z).

Владелец: «ТАРС не ленится на сценарий, хорошее описание - когда включать системные звуки, анимации, эффекты, плюс роль,
в которую должна превратиться личность». Пример: «ТАРС, поищи в «Мастере и Маргарите» описание кота Бегемота, его фразы и
поведение; теперь дадим задание личности - стать котом Бегемотом, ходить по этажу и развлекать народ». В сеансе 12:17Z
ТАРС ещё и включал музыку сам до отправки задания - описание это запрещает.

Каталог тулов - данные робота (#4932 шаг 3): описание из класса тула попадает в ``docker/sound/config/tool_catalog.json``
генератором, без релиза ядра; тест сверяет и класс, и каталог сессии.
"""

import pytest

from ._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:  # пакет tools тянет rclpy (навигация): без ROS - заглушки только на время импорта
    from rob_box_mcp_tools.tools import personality_task as pt
    from rob_box_mcp_tools.tools.personality_task import PersonalityTaskTool
_ros_stubs = _ros.fixture()

#: Разделы сценария и правила, без которых задание выходило «шаг 1: шутка» (сеанс 16.12.2026).
SCENARIO_MARKS = ("РОЛЬ", "ШАГИ", "РЕАКЦИИ", "КОНЕЦ", "search_web", "play_animation", "дословно", "сам ничего не включай")


@pytest.mark.parametrize("mark", SCENARIO_MARKS)
def test_description_asks_for_a_full_scenario(mark):
    assert mark in PersonalityTaskTool().description


def test_the_role_is_the_personality_s_role_not_the_operator_s():
    """Роль персонажа просят описать, а своё имя и роль оператора (ТАРС) - по-прежнему не вкладывать."""
    description = PersonalityTaskTool().description
    assert "свою роль оператора ей не вкладывай" in description
    assert "кем стать" in description


def test_a_role_scenario_fits_without_cutting():
    tool = PersonalityTaskTool()
    scenario = "РОЛЬ: кот Бегемот. " + "ШАГИ: проедь к точке, пошути. " * 90
    assert 2000 < len(scenario.strip()) < pt.TASK_MAX
    assert tool.execute(task=scenario).data["task"] == scenario.strip()


def test_the_session_catalog_carries_the_new_description():
    """Каталог сессии - файл продукта (conftest ставит env): правка тула доходит до модели без релиза ядра."""
    from rob_box_core.tool_catalog import get_tool

    entry = get_tool("personality_task")
    assert entry.description == PersonalityTaskTool().description
    assert "3000" in entry.parameters["properties"]["task"]["description"]
